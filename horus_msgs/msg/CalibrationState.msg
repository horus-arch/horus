# The calibrations of one node, and which of them it uses now.
#
# Every node that has calibrations publishes it on /horus/calibrations, when it changes and also once per second.

std_msgs/Header header         # stamp: when it was sent; there is no frame
string node                    # the node, e.g. /human/emg
string subject                 # the subject whose files are used, empty if none
string[] names                 # every calibration of the node, also one that has no unit yet
Calibration[] calibrations     # one for each calibration and unit of the node
string unkept                  # of a device: why its safety controller does not have the joint limits of the body of the
                               # subject (BodyState); empty when it has them, or when there is none
