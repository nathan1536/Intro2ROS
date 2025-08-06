# High-level command emitted by decision_node and consumed by planning/control
std_msgs/Header header

int8 INVALID          = -1
int8 CRUISE           = 0   # normal driving
int8 SLOW             = 1   # prepare to stop / yield
int8 STOP             = 2   # static stop at stop-line
int8 YIELD            = 3   # keep gap for merging traffic
int8 EMERGENCY_BRAKE  = 4   # full stop ASAP

int8 command
