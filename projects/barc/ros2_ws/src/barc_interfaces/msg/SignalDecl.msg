# A signal a routine declares in its `signals:` header: a ROS 2 topic it reads
# (`sub`) or writes (`pub`). There is no library of signals: each routine
# names its own, and BARC does not know which node is on the other end.
# routine_manager fills these from the file; motion_controller subscribes and
# publishes them while the routine runs, and undoes it when it ends.

string name               # the name the routine's expressions use

uint8 DIR_SUB=0           # the routine reads the topic
uint8 DIR_PUB=1           # the routine writes it
uint8 direction

string topic              # absolute, "/cell/lamp"
string type               # the full message type, "std_msgs/msg/Bool"
string field              # where the value is in the message ("data",
                          # "ranges[0]", "pose.position.z"); empty: the whole
                          # message as a pose (Pose, PoseStamped, JointState)

uint8 VALUE_BOOLEAN=0
uint8 VALUE_NUMBER=1
uint8 VALUE_STRING=2
uint8 VALUE_POSE=3
uint8 value_type          # what the field is, as an expression sees it

float64 stale             # [s] with no message for this long the signal is
                          # unknown; 0: the last value holds
uint8 QOS_RELIABLE=0
uint8 QOS_BEST_EFFORT=1
uint8 QOS_LATCHED=2       # reliable and transient-local
uint8 qos
