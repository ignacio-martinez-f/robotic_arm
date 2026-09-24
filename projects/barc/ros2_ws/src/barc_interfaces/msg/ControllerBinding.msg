# One control on the pendant and what it does right now.
#
# The GUI shows these so the operator never has to remember which button does
# what in which state. That is the whole reason bindings travel as data rather
# than living in the GUI's source: the pendant changes what it does as the arm
# changes state, and a printed card on the wall would be wrong half the time.

string control     # the physical control: "A", "Y", "L3", "PAD_UP", "HOME"
string action      # the action it asks for: "save_point", "estop", ...; empty
                   # for a control that is reported, not bound (the sticks)
string label       # what to show the operator, in English
