# One driver of a sensor of the setup that runs: a part of SessionState.

string node                      # the node of the driver, e.g. "/sensors/emg"
bool lifecycle                   # false: HORUS only starts its program, and cannot start or stop the node alone
horus_msgs/SensorButton[] buttons # the services of the driver that the operator can call, in the order of the setup
