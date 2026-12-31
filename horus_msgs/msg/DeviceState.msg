# What a device does now. Its generator server publishes it at 10 Hz: it is the one that switches the hardware and
# the controllers of the device.

uint8 STATE_STARTING = 0   # it is being switched on, or not everything of it has spoken yet
uint8 STATE_OFF = 1        # the operator switched it off: its link is closed
uint8 STATE_READY = 2      # it works, and no behavior moves it
uint8 STATE_MOVING = 3     # a behavior moves it
uint8 STATE_STOPPED = 4    # its safety controller stopped it
uint8 STATE_FAILED = 5     # its hardware failed, its program ended, or it went silent
uint8 STATE_ACTUATORS_OFF = 6   # connected, with the actuators off: it measures, and can be calibrated, but nothing
                                # moves it

std_msgs/Header header     # stamp: when it was sent; there is no frame
uint8 state                # STATE_*
string behavior            # the one that runs, empty when none does
string reason              # for people: what it waits for, or why it stopped or failed
string[] behaviors         # every behavior that it can run, by name
