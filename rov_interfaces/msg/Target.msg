# One task target (gate, pole, bucket) picked from the detections.
# The mission node steers on this.
std_msgs/Header header
bool found               # false -> nothing seen, the other fields are meaningless
string label             # what was picked, e.g. "gate", "red_flare", "blue_drum"
float32 cx               # -1 left .. +1 right  (steer yaw / sway on this)
float32 cy               # -1 top  .. +1 bottom (steer heave on this; down camera: surge)
float32 size             # box width / image width, 0..1 (bigger = closer)
float32 confidence
# Gate only: (left post height - right post height) / sum. 0 = facing the gate square,
# + = left post closer (gate turned towards our left). 0 for every other target.
float32 skew
