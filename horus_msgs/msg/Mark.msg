# A moment of a trial that the operator marked.

uint32 number                    # 1 for the first one of the trial
builtin_interfaces/Time stamp    # the moment, on the clock of the computer: also in a simulation, which has a time of its own
float64 seconds                  # the moment, since the trial started [s]
string text                      # what the operator wrote, then or later; empty if nothing
