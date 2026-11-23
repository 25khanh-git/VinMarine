"""Run the team's YOLO11n model on camera frames and publish every detection.

image_raw (sensor_msgs/Image) -> detections (rov_interfaces/DetectionArray)
                               -> detections/image (annotated, only when debug:=true)

backend:=rknn  Orange Pi 5 NPU via rknnlite (the .rknn file in models/)
backend:=onnx  laptop CPU via onnxruntime; needs the RKOPT .onnx the .rknn was built from
               (pass model_path:=...onnx). Same 9 outputs, same decoder.
"""
import hashlib
import json
import os
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from rov_interfaces.msg import Detection, DetectionArray
from rov_sensors.rknn_contract import (
    SAUVC_R4_CLASS_NAMES,
    decode_rknn_three_branch,
    letterbox_bgr,
    scale_boxes_to_original,
)

# Box colour per class for the debug image (BGR)
COLORS = [(0, 255, 0), (0, 140, 255), (0, 0, 255), (0, 255, 255),
          (255, 0, 0), (255, 128, 0), (60, 20, 220), (255, 0, 255)]


class RknnBackend:
    def __init__(self, path, npu_core):
        from rknnlite.api import RKNNLite
        self.rt = RKNNLite()
        if self.rt.load_rknn(path) != 0:
            raise RuntimeError('RKNNLite could not load the model')
        # Pin each camera to its own NPU core so front + down run in parallel
        cores = {0: RKNNLite.NPU_CORE_0, 1: RKNNLite.NPU_CORE_1, 2: RKNNLite.NPU_CORE_2}
        core = cores.get(npu_core, RKNNLite.NPU_CORE_AUTO)
        if self.rt.init_runtime(core_mask=core) != 0:
            raise RuntimeError('RKNNLite could not initialise the NPU')

    def run(self, rgb_nhwc):
        return self.rt.inference(inputs=[rgb_nhwc], data_format=['nhwc'])

    def close(self):
        self.rt.release()


class OnnxBackend:
    def __init__(self, path):
        import onnxruntime as ort
        self.sess = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
        self.input_name = self.sess.get_inputs()[0].name

    def run(self, rgb_nhwc):
        # The .rknn bakes in mean 0 / std 255; for ONNX we do that ourselves
        x = rgb_nhwc.transpose(0, 3, 1, 2).astype(np.float32) / 255.0
        return self.sess.run(None, {self.input_name: x})

    def close(self):
        pass


class YoloDetector(Node):
    def __init__(self):
        super().__init__('yolo_detector')
        share = get_package_share_directory('rov_sensors')
        manifest_path = self.declare_parameter(
            'manifest', os.path.join(share, 'models', 'MODEL_MANIFEST.json')).value
        with open(manifest_path, encoding='utf-8') as f:
            self.manifest = json.load(f)
        if tuple(self.manifest['class_names']) != SAUVC_R4_CLASS_NAMES:
            raise ValueError('MODEL_MANIFEST class list is not the 8-class gate-post layout')

        backend = self.declare_parameter('backend', 'rknn').value
        # Empty = the .rknn shipped in rov_sensors/models
        model_path = os.path.expanduser(self.declare_parameter('model_path', '').value) \
            or os.path.join(share, 'models', self.manifest['model_file'])
        self.conf = float(self.declare_parameter(
            'confidence', float(self.manifest['confidence'])).value)
        self.iou = float(self.declare_parameter('nms_iou', float(self.manifest['nms_iou'])).value)
        self.debug = bool(self.declare_parameter('debug', False).value)
        npu_core = int(self.declare_parameter('npu_core', -1).value)

        if backend == 'rknn':
            self.check_sha(model_path)
            self.model = RknnBackend(model_path, npu_core)
        elif backend == 'onnx':
            self.model = OnnxBackend(model_path)
        else:
            raise ValueError(f'backend must be rknn or onnx, got {backend}')

        self.bridge = CvBridge()
        self.pub = self.create_publisher(DetectionArray, 'detections', 10)
        self.debug_pub = None
        if self.debug:
            self.debug_pub = self.create_publisher(Image, 'detections/image', 1)
        # Depth-1 sensor QoS: if inference is slower than the camera, drop old frames, never lag
        self.create_subscription(Image, 'image_raw', self.on_image, qos_profile_sensor_data)
        self.get_logger().info(
            f'YOLO ready ({backend}, {os.path.basename(model_path)}, conf={self.conf})')

    def check_sha(self, path):
        with open(path, 'rb') as f:
            digest = hashlib.sha256(f.read()).hexdigest()
        if digest != self.manifest['rknn_sha256']:
            raise ValueError(f'{path} SHA-256 does not match MODEL_MANIFEST.json')

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w = frame.shape[:2]

        padded, scale, pad = letterbox_bgr(frame)
        rgb = np.ascontiguousarray(cv2.cvtColor(padded, cv2.COLOR_BGR2RGB)[None])
        t0 = time.perf_counter()
        outputs = self.model.run(rgb)
        infer_ms = (time.perf_counter() - t0) * 1000.0
        shapes = None if outputs is None else [list(np.shape(a)) for a in outputs]
        if shapes != self.manifest['output_shapes']:
            self.get_logger().error('Model returned an unexpected output layout',
                                    throttle_duration_sec=2.0)
            return
        dets = decode_rknn_three_branch(outputs, conf_thresh=self.conf, iou_thresh=self.iou,
                                        class_names=SAUVC_R4_CLASS_NAMES)
        dets = scale_boxes_to_original(dets, (h, w), scale, pad)

        out = DetectionArray()
        out.header = msg.header
        out.image_width = w
        out.image_height = h
        out.inference_ms = float(infer_ms)
        for d in dets:
            x1, y1, x2, y2 = d['box']
            det = Detection()
            det.class_name = d['class_name']
            det.class_id = d['class_id']
            det.confidence = d['confidence']
            det.x1, det.y1, det.x2, det.y2 = x1, y1, x2, y2
            det.cx = (x1 + x2) / w - 1.0
            det.cy = (y1 + y2) / h - 1.0
            out.detections.append(det)
        self.pub.publish(out)

        if self.debug_pub is not None:
            self.publish_debug(frame, msg.header, dets, infer_ms)

    def publish_debug(self, frame, header, dets, infer_ms):
        img = frame.copy()
        for d in dets:
            x1, y1, x2, y2 = (int(v) for v in d['box'])
            c = COLORS[d['class_id'] % len(COLORS)]
            cv2.rectangle(img, (x1, y1), (x2, y2), c, 2)
            cv2.putText(img, f"{d['class_name']} {d['confidence']:.2f}", (x1, max(12, y1 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1, cv2.LINE_AA)
        cv2.putText(img, f'{infer_ms:.0f} ms', (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 255), 2, cv2.LINE_AA)
        m = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        m.header = header
        self.debug_pub.publish(m)

    def destroy_node(self):
        self.model.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = YoloDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
