# Timestamped traffic-light classification
# frame_id should be the camera frame that generated the detection
std_msgs/Header header

int8 UNKNOWN        = -1
int8 RED            = 0
int8 YELLOW         = 1
int8 GREEN          = 2

int8 state                # chosen enumeration value
float32 confidence # Detection confidence
int32 x            # x-coordinate of center
int32 y            # y-coordinate of center
int32 width        # width of bounding box
int32 height       # height of bounding box
float32 distance          # metres to stop-line (≥0 if known, else −1)
