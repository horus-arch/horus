# What the behavior that runs on a device takes while it runs: values that the operator or a program sets, such as
# the targets of a movement by hand. The generator server of the device publishes it when a behavior starts or
# ends and when an input is set; a new subscriber gets the last one.
#
# A client draws a control for each input and sets it with SetInputs. An input that is a command of the safety
# controller has its name, so its range is there: the parameters <name>/<interface>.min and .max.

string behavior      # the behavior that runs; empty when none runs, or when it takes no inputs
string[] inputs      # their names, such as right_knee_sagittal/position
float64[] targets    # one per input: where it goes, in its unit; NaN until it is set
