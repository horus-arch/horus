# One calibration of one unit of a node: whether it has a result, and the file that holds it.

string calibration    # name, from the settings of the node
string unit           # one sensor of the node, e.g. a muscle
bool calibrated       # the node uses a result for it now
string file           # the file of that result, relative to the data folder; empty when it was not saved
bool limits           # its result is a limit of the subject, which the safety controller of the device keeps
bool applied          # for such a limit: the safety controller has it, or has none when there is no result. True for
                      # every other calibration
bool until_done       # it collects until the operator says that it is done (the service ~/finish of the
                      # node), not for a time
string[] fields       # what the operator types for it, e.g. threshold and maximum; empty for a calibration that
                      # collects data
float64[] values      # the typed values in use, one per field; empty when there are none
