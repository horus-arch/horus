# The setups that can be started, and the one that runs.
#
# The launcher publishes it when it changes, and also once per second.

uint8 STATUS_NONE = 0        # no setup runs
uint8 STATUS_STARTING = 1    # its programs are started, and its supervisor has not spoken yet
uint8 STATUS_RUNNING = 2     # its supervisor speaks
uint8 STATUS_STOPPING = 3    # its programs are told to end
uint8 STATUS_FAILED = 4      # it ended without being asked to

std_msgs/Header header       # stamp: when it was sent; there is no frame
string[] setups              # the names that can be started
string[] titles              # what each is called, for people
string[] descriptions        # what each is, for people
uint8 status                 # STATUS_*
string setup                 # the one that starts, runs, stops or failed; empty if none
string message               # for people: what happens, or why it failed
