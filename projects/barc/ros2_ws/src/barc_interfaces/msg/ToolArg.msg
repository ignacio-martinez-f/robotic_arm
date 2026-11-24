# The argument of one tool action, as its sheet declares it (tool_schema,
# `arg`). Part of ToolState and ToolEntry, one per action, in the order of
# their `actions`.
#
#   close_to: {arg: {unit: mm, range: [0, 29], default: 20}, set: {jaw: arg}}
#
# A routine step or a button gives the value in `unit`; with unit "%" the
# value spreads over the range of each output that takes it.

bool has_arg              # false: the action takes no value
string unit               # "mm", "%"... the channel's unit, or "%"
float64 min               # what may be asked, in `unit`
float64 max
bool has_default          # false: a value must always be given
float64 default_value     # what a step or a button with no value gets
