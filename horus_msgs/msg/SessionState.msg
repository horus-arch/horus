# What the session keeps now: the subject, the trial that is recorded, and the sensors of the setup that runs.
#
# The session publishes it when it changes, and also once per second.

std_msgs/Header header           # stamp: when it was sent; there is no frame
string subject                   # the selected subject, empty if none
string trial                     # the trial that is recorded, empty if none
string protocol                  # the protocol of that trial
bool recording                   # the recorder writes that trial now: what is sent from here on is in it
string folder                    # folder of that trial, or of the last one
string outcome                   # how the last trial ended: completed, stopped, failed, emergency_stop or
                                 # interrupted. Empty while one is recorded, and before the first
string problem                   # what the recording of that trial, or of the last one, lacks; empty if nothing
horus_msgs/Mark[] marks          # the moments that the operator marked in that trial, or in the last one
bool ready                       # the recorder waits: the next trial is recorded from its first moment
horus_msgs/Sensor[] sensors      # every driver of the setup, in its order; empty for a setup with its own launch file
