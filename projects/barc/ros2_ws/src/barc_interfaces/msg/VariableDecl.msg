# A variable of a routine: from its `variables:` header, or a pose a
# `read_pose` step writes. Reset at the start of every lap of a cyclic routine
# (the owner, 2026-12-03): a lap does not depend on what the one before left.

string name
uint8 type                # SignalDecl.VALUE_*
string initial            # an expression giving the starting value; empty
                          # for a pose, which is unknown until it is read
