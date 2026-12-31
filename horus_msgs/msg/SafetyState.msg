# What the safety controller of a device does now: whether the references that are sent to it reach the device.
#
# The safety controller publishes it at 20 Hz while its control loop runs.

uint8 STATE_IDLE = 0     # no behavior moves the device: each command does what its `on_idle` says
uint8 STATE_PASS = 1     # it follows the reference
uint8 STATE_STOP = 2     # something went wrong: each does what its `on_stop` says, until the operator resets

std_msgs/Header header   # stamp: when it was sent; there is no frame
uint8 state              # STATE_*
string reason            # for people, e.g. "idle" or "stopped: the reference was lost"
