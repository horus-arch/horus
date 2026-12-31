# Operating mode of the system. It says who may move the devices now, and which devices.
#
# The supervisor publishes it when it changes, and also all the time at a fixed rate: a safety controller
# stops its device when the supervisor goes silent.
#
# The numbers of the modes and causes never change, because recordings keep them. A missing one is not used.

uint8 MODE_INIT = 0              # starting, nobody may move the devices
uint8 MODE_STANDBY = 1           # ready, nobody may move the devices
uint8 MODE_RUN = 2               # the protocol moves the devices
uint8 MODE_RECOVERY = 4          # the recovery tree moves the devices, after the protocol failed
uint8 MODE_EMERGENCY_STOP = 5    # stopped until the operator resets, nobody may move the devices

uint8 CAUSE_NONE = 0             # nothing happened yet
uint8 CAUSE_EMERGENCY_STOP = 1   # somebody pressed the emergency stop
uint8 CAUSE_FAULT = 2            # a critical source has an error or is silent
uint8 CAUSE_OPERATOR_LOST = 3    # the operator went silent: the page, the console or a program
uint8 CAUSE_TREE_FAILED = 4      # the tree of the mode failed
uint8 CAUSE_TREE_DONE = 5        # the tree of the mode is done
uint8 CAUSE_READY = 6            # everything that the start waited for is there
uint8 CAUSE_START = 7            # the operator started a protocol
uint8 CAUSE_STOP = 9             # the operator stopped what ran
uint8 CAUSE_RESET = 10           # the operator released the emergency stop

std_msgs/Header header           # stamp: when it was sent; there is no frame
builtin_interfaces/Time started  # when this supervisor started. A device that stopped stays stopped when another
                                 # supervisor takes over, until the operator resets that one
uint8 mode                       # MODE_*
string[] may_move                # devices that may move now, by name: those of the tree that runs. Empty
                                 # when nobody may move a device
uint8 cause                      # CAUSE_*: what brought it into this mode, for programs
string reason                    # why it is in this mode, for people
string tree                      # tree that runs, empty if none
bool operator_connected          # an operator sends a heartbeat, or none is required. While a protocol runs: the one
                                 # who started it
string requester                 # who started the protocol that runs, empty if nobody said a name
string[] faults                  # critical sources with an error or silent; they prevent a reset
string[] waiting                 # what the start still waits for
string[] warnings                # problems of other sources, and of steps of the protocol that runs or ran last;
                                 # the run continues
string[] protocols               # names that the operator can start
string[] not_recorded            # those of them that leave no trial. Empty while a program runs: a program always does
string[] switched_off            # devices whose hardware the operator switched off: no fault, nothing waits for
                                 # them, a protocol that names one is refused
string[] actuators_off           # devices that are connected with their actuators off: no fault, nothing waits for
                                 # them, a protocol that names one is refused
string[] calibrating             # <node>/<calibration> that the protocol which runs starts now: the only
                                 # calibrations that a node accepts while a device may move
