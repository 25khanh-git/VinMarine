# All detections from one camera frame
std_msgs/Header header   # stamp + frame_id copied from the source image
uint32 image_width
uint32 image_height
float32 inference_ms     # time spent in the model call
Detection[] detections
