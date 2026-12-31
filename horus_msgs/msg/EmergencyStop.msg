# An emergency stop says whether it is pressed: a button, a page or a program, on /horus/supervisor/estop.
#
# The safety controllers and the supervisor both read it. While it is pressed it is sent again and again, at least
# 4 times per second, so that a lost message does not matter; a reset is refused until it is released or silent for
# 1 s. A real button also says all the time that it is not pressed, and is named in `buttons` of the supervisor: then
# a button that is silent is a fault.

string source    # who it is, e.g. "wall button"
bool pressed     # true stops every device
