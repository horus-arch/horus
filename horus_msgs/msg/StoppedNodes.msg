# The nodes that the operator stopped. What they no longer do is no fault: somebody asked for it.
#
# The lifecycle manager publishes it before it stops or starts a node, and also once per second.

std_msgs/Header header       # stamp: when it was sent; there is no frame
string[] nodes               # full names, e.g. "/sensors/emg"; empty if none is stopped
