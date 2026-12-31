# The body of the selected subject: what was measured, and what the model is made from.
#
# The node of the body model publishes it when it changes, and also once per second.

std_msgs/Header header                     # stamp: when it was sent; there is no frame
string subject                             # the selected subject, empty if none
string proportions                         # table used for what was not measured, e.g. male
string[] tables                            # the tables that can be chosen
human_msgs/Anthropometrics measurements    # as in the file of the subject; 0 is not measured
string[] estimated                         # the parts of the body that are taken from the table, e.g. upper_leg
float32 height                             # of the body that is shown [m]
float32 mass                               # of the body that is shown [kg]
JointLimits[] limits                       # of the joints for which the subject or the table has one
string problem                             # why the file of the subject cannot be used, empty if it can
