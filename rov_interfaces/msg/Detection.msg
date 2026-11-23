# One object found by the YOLO model in one camera frame
string class_name        # e.g. navigation_gate_post, red_flare, blue_drum
int32 class_id           # index in MODEL_MANIFEST.json class_names
float32 confidence       # 0..1

# Box in pixels of the original camera image (x right, y down)
float32 x1
float32 y1
float32 x2
float32 y2

# Box centre normalised to the image: -1 = left/top edge, 0 = centre, +1 = right/bottom edge
float32 cx
float32 cy
