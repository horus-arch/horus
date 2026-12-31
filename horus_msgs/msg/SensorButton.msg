# A service of a driver that the operator can call: a part of Sensor. The file of the setup names it.

string name                      # what it is called for people, e.g. "Calibrate"
string service                   # full name of a std_srvs/Trigger, e.g. "/sensors/emg/calibrate"
string hint                      # what the person or the operator must do for it; empty if nothing
bool confirm                     # ask the operator before it is called
