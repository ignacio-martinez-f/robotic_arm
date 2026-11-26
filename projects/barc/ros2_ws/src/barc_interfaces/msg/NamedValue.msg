# One named value a tool reports: a reading, or a result of an action.
# `torque: 1.21 N·m`, `found: 1`, `part: "M4 screw"`.

string name               # as the sheet's `results` names it
float64 value             # booleans as 1 / 0
string unit               # "N·m", "mm", "" when it has none
string text               # when the value is not a number; value is then 0
