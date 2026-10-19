# The teaching session: the draft being taught, and where in it the cursor is.
# Published by routine_manager, latched, on every change.
#
# TEACHING WORKS ON A DRAFT, NOT ON A ROUTINE. A session opens a draft with no
# name -- empty, or a copy of a routine of the library -- and everything taught
# goes into it. It becomes a routine only when the session is FINISHED, which is
# when its name and its folder are asked for; DISCARDED, it is gone and the
# routine it was copied from is as it was. So a session can always be thrown
# away whole, and a routine is never half rewritten.
#
# The draft is a file, written on every change, outside the library (it is in
# no catalogue). A session cut short -- the window closed, the nodes stopped --
# leaves it there: `pending` says so, and the next session resumes it or
# discards it.
#
# The cursor is the session's, not a screen's: the pad moves it and the table
# shows it, and the other way round. What is taught goes in AFTER it.

std_msgs/Header header

bool active               # a session is open: `steps` and `cursor` are its draft's
bool pending              # no session, but a draft was left on disk

string description        # the draft's own, as a routine's: asked for at the end
string origin_name        # the routine the draft was copied from; empty if new
string origin_folder      # and the folder that routine is in
string library_path       # the library's folder: where a new routine goes by default

int32 cursor              # index in `steps`; -1 with an empty draft
RoutineStep[] steps         # the draft, as load_routine would give it
