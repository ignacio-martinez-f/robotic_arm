# Published by mode_manager. It is the single source of truth for what the
# system is doing and what it will accept right now.
#
# mode_manager AUTHORISES, it never commands motion: this message says what is
# allowed, and motion_controller is the only node that turns an allowed command
# into movement. Every other node reads this to know whether to offer a control
# or grey it out (the GUI), or whether to forward an input at all (input_router).

std_msgs/Header header

# ---------------- Execution state ----------------
# This is a STATE, not a mode an operator selects. It says what the arm is
# DOING, the way a CNC controller reports Idle / Run / Jog, and IDLE is the base
# state everything returns to.
#
# JOG, MOVE and AUTO are entered BY ASKING FOR THE WORK, never by asking for the
# state: send a jog step and the arm is in JOG until the step finishes, then it
# is IDLE again. Nobody authorises MOVE and then moves; that would make the
# state a permission granted in advance and leave it lying around after the work
# was done. They end on their own, and STOP ends them early.
#
# TEACH is the exception, and the only session state: it is entered and left
# deliberately, because "I am teaching a route" cannot be inferred from a
# movement. See base_mode below.
#
# JOG and MOVE stay separate because their RISK differs, not their name: in JOG
# the travel is bounded by the operator's gesture, in MOVE the arm is given a
# destination and crosses the workspace on its own.
uint8 MODE_IDLE=0        # base state: holding position, ready to accept work
uint8 MODE_JOG=1         # an increment is running, bounded by the gesture
uint8 MODE_MOVE=2        # one destination is running: joints, pose or waypoint
uint8 MODE_AUTO=3        # a stored route is running
uint8 MODE_ESTOP=4       # stop that somebody ASKED for; rearm and carry on
uint8 MODE_ALARM=5       # fault the system DETECTED; see alarm_cause
uint8 MODE_TEACH=6       # teaching session: jog and save points, no route runs
uint8 MODE_ARRIVED=7     # just finished a goal: a short hold before IDLE
uint8 MODE_UNREACHABLE=8 # the last goal could not be reached: a short hold,
                         # same as ARRIVED and for the same reason -- a result
                         # that only lives in the log is a result nobody reads.
                         #
                         # It is a WARNING, not an alarm: this says the
                         # request could not be met, not that something broke.
                         # The arm is fine and alarm_cause stays ALARM_NONE.
                         # It holds like ARRIVED does -- nothing new is accepted
                         # while it is being read -- so three clicks in a row do
                         # not stack three goals before the first is seen.
                         #
                         # NO ES DECORACION. Durante este rato no se autoriza
                         # nada -- ni jog ni metas ni rutas -- y por eso es un
                         # estado y no un cartel que pinte la pantalla: si la
                         # ventana dijera "llego" mientras el sistema sigue
                         # aceptando ordenes, estaria mintiendo sobre lo unico
                         # que importa saber antes de tocar un boton.
                         #
                         # Existe porque el final de un movimiento y el reposo
                         # se confundian: el brazo pasaba de MOVIENDO a REPOSO
                         # en un cuadro, y no habia forma de ver que la meta se
                         # habia alcanzado en vez de cancelado.
uint8 MODE_NO_PORT=9     # nobody has chosen a port. Nothing is missing and
                         # nothing has gone wrong: what is left to do is to
                         # choose one and press Open. Grey on the screen.
uint8 MODE_DISCONNECTED=10
                         # a port was asked for and the arm does not answer
                         # through it: the connection is still coming
                         # (CONNECTING), it was lost (LINK_LOST) or the attempt
                         # gave up (FAILED). The way out is to wait for the
                         # reconnection, fix the cable, or close the port and
                         # try another.
                         #
                         # TWO MODES AND NOT ONE, for the same reason ESTOP and
                         # ALARM are two with the same permissions: what sets
                         # them apart is who caused it and what the way out is.
                         # One mode with two texts would paint "you have not
                         # chosen" and "what you chose does not answer" in the
                         # same colour, and the colour of the banner is the
                         # first thing anybody reads.
                         #
                         # Both are derived by mode_manager from /link_state
                         # (link_manager), never selected: no /link_state yet,
                         # or port NONE, is NO_PORT; a port set with a phase
                         # other than CONNECTED is DISCONNECTED. They OUTRANK
                         # everything, ALARM and ESTOP included: with no link
                         # nothing is known about the arm, and showing a stop
                         # or an alarm would claim something nobody can see.
                         # The latch and the alarm survive underneath and come
                         # back on reconnection; status_message says so in the
                         # meantime. All three allow_* are false in both.
uint8 mode

# The state the system RETURNS TO when the current activity ends: IDLE or TEACH.
#
# Read this, not `mode`, to decide which panel to show or which pendant profile
# to load. Jogging inside a teaching session honestly reports mode JOG for as
# long as the arm moves, and a GUI keyed on `mode` would tear its teach panel
# down and rebuild it on every nudge of the stick. `mode` is for the header;
# base_mode is for the interface.
uint8 base_mode

# ESTOP vs ALARM is about who called it. An estop was requested, so rearming is
# an operator decision. An alarm means something is wrong: clearing it without
# fixing the cause would paper over the fault, and whatever detected it will
# simply raise it again on the next check.

# ---------------- Alarm code ----------------
# Meaningful only while mode is MODE_ALARM.
#
# Numbered like a GRBL alarm, and for the same reason: an operator staring at a
# stopped machine needs to know WHICH fault it is and WHAT TO DO about it, not
# just that something went wrong. Every alarm therefore travels as three things:
# a stable number to look up and report, the specific detail of this occurrence,
# and the action that clears it.
#
#   ALARM:1  base tilt
#   ALARM:2  joint outside its travel
#   ALARM:3  encoder mismatch (steps lost)
#   ALARM:4  homing/SYNC failed
#   ALARM:5  route holds unreachable points
#   ALARM:6  other, see the detail
#   ALARM:7  a joint's encoder reads nothing
#   ALARM:8  the encoder bus is down
#   ALARM:9  a driver is off when it should not be
uint8 ALARM_NONE=0
uint8 ALARM_TILT=1              # the base tipped past its threshold (MPU6050)
uint8 ALARM_JOINT_LIMIT=2       # a joint is outside its designated travel.
                                # Detectable even with the driver unpowered:
                                # the encoder sits on the joint axis, not on
                                # the motor, so a joint pushed by hand still
                                # reports its true position.
uint8 ALARM_ENCODER_MISMATCH=3  # commanded and measured have diverged: steps lost
uint8 ALARM_HOMING_FAILED=4     # homing or SYNC did not converge
uint8 ALARM_ROUTE_INVALID=5     # a route point falls outside the current limits,
                                # typically a route taught before the model changed
uint8 ALARM_OTHER=6             # see alarm_detail
uint8 ALARM_ENCODER_LOST=7      # a joint reports no reading at all. Different
                                # from a MISMATCH, which means the reading and
                                # the command disagree: here there is nothing to
                                # compare. Remedy is that joint's connector.
uint8 ALARM_ENCODER_BUS=8       # the node that reads the encoders went quiet,
                                # so every joint is blind at once. Remedy is the
                                # bus, not any one joint -- and telling those
                                # two apart is most of what an alarm is for.
uint8 ALARM_DRIVER_FAULT=9      # a driver that SHOULD be enabled is not.
                                # Deliberately not "disabled": disabled is the
                                # normal state under an estop, and alarming on
                                # it would put an alarm on top of every stop.
uint8 alarm_cause

# ---------------- What the alarm DOES ----------------
# Not every fault deserves the same response, and getting this wrong is not a
# matter of taste. The categories are IEC 60204-1's.
#
# The one that is missing matters most: nothing here de-energises EXCEPT the
# arm actually going over. De-energising a gravity-loaded joint to protect
# somebody can create the hazard it meant to prevent -- the arm falls. A lost
# encoder is serious for the machine and dangerous to nobody, so it stops the
# arm and leaves it holding.
#
# DEENERGISE exists for exactly one situation: the base past its tipping point.
# There, holding position is a fiction -- the assembly is going over on gravity,
# the motors are being back-driven, and staying energised damages them without
# helping anyone. It is also the one hazard the system can see and a person
# cannot, which is what the estop button is for.
#
# If you are adding an alarm and reaching for DEENERGISE, the answer is almost
# certainly HALT.
# The numbering is not in order of severity, and that is deliberate: HALT is
# ZERO so that it is what an unset field means. A uint8 defaults to 0, and a
# caller who forgets this must end up stopping the arm, never silencing a fault.
# Compare with SEVERITY_RANK in mode_manager, never with < and >.
uint8 SEVERITY_HALT=0        # controlled stop NOW, power kept   (cat. 2)
uint8 SEVERITY_NOTICE=1      # shown and logged; nothing is blocked
uint8 SEVERITY_BLOCK=2       # start nothing new; what is running may finish
uint8 SEVERITY_DEENERGISE=3  # power removed, rearm required     (cat. 0)
uint8 alarm_severity

string alarm_detail             # what happened THIS time: the joint and angle,
                                # the route and point. Already localised.
string alarm_action             # what the operator has to do before it clears.
                                # Carried rather than looked up in the GUI, so
                                # the two can never fall out of step.

# ---------------- Authorised input source ----------------
# WHAT IT CARRIES TODAY: the kind of source the current state implies, looked up
# in a table indexed by `mode` (SOURCE_FOR_MODE, mode_manager). JOG, MOVE and
# TEACH all map to SOURCE_GUI, so a jog done with the pendant travels as
# SOURCE_GUI, and SOURCE_JOY is emitted by nobody in the workspace.
#
# It is NOT the arbitration between the pendant and the GUI. That one exists and
# works, but it lives in input_router._owner -- last active source wins, and
# holds the arm for owner_hold after the last step -- and it never leaves that
# node, which is also the only node that can see which peripheral is being
# touched. Nor could this field carry it as things stand: TriggerAction has no
# origin field, so every action that arrives through ~/ui_action is one and the
# same claimant, pendant buttons included.
#
# Making it true means giving the requests an origin and letting input_router
# publish who holds the arm. That is pending work, not an oversight, and the
# constants stay as they are so the numbers are still free when it is done.
uint8 SOURCE_NONE=0
uint8 SOURCE_GUI=1
uint8 SOURCE_JOY=2
uint8 SOURCE_ROUTE=3     # motion_controller playing back a loaded route
uint8 authorised_source

# ---------------- What is allowed right now ----------------
# Derived from system HEALTH and from whether the arm is already busy, not from
# a mode granted in advance. Kept explicit so a node never has to re-derive the
# policy: it asks, it does not guess.
#
# These say which KINDS of motion are authorised, not whether one may start this
# instant. While something runs, ITS flag stays true and the other two go false:
# motion_controller rereads its own flag between the segments of a route, so
# clearing it would make a running route revoke itself halfway through.
#
# Whether a SECOND request of the same kind may start is settled inside
# motion_controller, which claims the arm under a lock. Mutual exclusion needs
# an instant, and a topic is always at least one message behind. For greying out
# a control, read motion_active.
bool allow_jog
bool allow_goal
bool allow_route

# ---------------- Live status ----------------
bool motion_active        # a goal or route is executing
# ---------------- The estop, and who can clear it ----------------
# One latched state with TWO SOURCES. The task at the arm is identical either
# way -- de-energise the drivers and stop -- and only the propagation differs:
# the physical button reaches the firmware directly, without ROS, while a
# virtual one travels mode_manager -> system_watchdog -> firmware. That is why
# the fast path is never the ROS path and the ROS path never has to be fast: the
# button is resolved in hardware, and a virtual stop is pressed by a human whose
# reaction time dwarfs a topic hop.
#
# THE LATCH IS ITS OWN STATE, not a function of the two flags below. Either
# source raises it and only `rearm` lowers it, so the ordinary state of a stop
# somebody has already untwisted is hw false, sw false, LATCHED TRUE, mode
# ESTOP, "boton liberado; rearma para continuar". Whoever recomputes hw||sw
# from here reads "safe" in exactly the state that demands a rearm. Releasing
# the mushroom does not restart the arm because a mushroom is often released by
# whoever is closest, not by whoever knows why it was hit.
#
# The flags below are the SOURCES: they say where the stop came from, and each
# one governs what it takes to get out of it.
bool estop_latched        # the stop itself. Read this to decide
bool estop_hw             # the physical button. Mirrored from what the arm
                          # reports; ROS never writes it. Clears only when the
                          # button is released, and while it is up `rearm`
                          # refuses: it clears estop_sw, says the button is
                          # still down and leaves the latch up, because
                          # releasing a physical latch from a screen would tell
                          # an operator the machine is ready with the mushroom
                          # still down.
bool estop_sw             # asked for from the GUI or the pendant. Those two are
                          # deliberately NOT distinguished: nothing downstream
                          # cares which screen or which thumb it came from. The
                          # only distinction that matters is whether clearing it
                          # needs somebody to walk to the machine.

# Note for whoever writes system_watchdog: a virtual estop is commanded by
# watching estop_sw here, not by a service. And what the arm REPORTS is the
# truth about the drivers -- do not assume the order arrived. Which joints
# de-energise is firmware policy and must never travel as a ROS message: J2 and
# J3 hold the arm against gravity, and a stale config that dropped them would
# turn a safety stop into a fall.
bool link_ok              # the bridge to the arm is alive (system_watchdog)
string active_frame       # reference frame for jog and cartesian goals
string status_message     # short human-readable reason, for the GUI header

# THE WORK ORIGIN, the machine's equivalent of a CNC work offset.
#
# Where the operator pressed "set zero". Everything that shows coordinates can
# then offer the same two readings a CNC offers: absolute, measured from the
# base, and relative, measured from here.
#
# IT LIVES HERE AND NOT IN AN INTERFACE, and that is the whole point. A zero
# that only one screen knew about would have the pendant and the screen
# disagreeing about where the arm is, and a `goto 0,0,0` would not go to the
# zero anybody marked. Published, every interface reads the same one.
#
# TRANSLATION ONLY, like GRBL's. Rotating the work frame is a different feature
# and a heavier one: it changes what a jog along +X means, so it belongs with
# the jog panel and not with a readout.
#
# Motion does NOT use this yet -- for now it only changes what is displayed.
# Whoever wires goals to it must decide what a relative goal means while the
# origin is unset, and must refuse rather than silently fall back to absolute.
# HAY VARIOS, como los G54..G59 de una fresadora, mas el absoluto. Uno solo
# obligaba a volver a marcar cada vez que se cambia de pieza o de cara, y quien
# tiene que volver a marcar acaba no marcando.
uint8 WORK_SPACE_ABSOLUTE=0   # el cero de la maquina, que no se marca
uint8 WORK_SPACES=3           # cuantos relativos hay
                              # ATADA A work_space_set, al final del mensaje:
                              # ese bool[N] lleva el 3 escrito a mano porque un
                              # .msg no sabe multiplicar. Suben juntas o no
                              # sube ninguna: subir solo esta deja un espacio
                              # que se puede seleccionar y cuyo "marcado" no
                              # cabe en el array, y la pantalla leeria fuera.
uint8 active_work_space       # 0 = absoluto, 1..WORK_SPACES = relativo N

# EL CERO MAQUINA: donde cae la punta con las juntas en su cero. Es el origen
# del espacio absoluto, y no es el origen de base_link: base_link esta en el eje
# de la cintura, dentro de la maquina, y no es un sitio al que el brazo pueda ir.
# El cero maquina si -- se llega pulsando HOME -- y por eso es el que sirve de
# referencia, igual que en una fresadora.
float64[3] machine_origin      # x, y, z en base_link                       [m]

# El origen del espacio ACTIVO, ya elegido, para que quien haga cuentas no
# tenga que indexar nada ni saber cuantos hay. Con el absoluto activo es el
# cero maquina; con un relativo, el que se marco en el.
float64[3] work_origin        # x, y, z del cero activo, en base_link      [m]
bool work_origin_set          # si el espacio ACTIVO tiene cero marcado

# Cuales de los relativos estan marcados, para que una pantalla pueda ensenar
# que el 2 esta vacio sin tener que elegirlo para averiguarlo. Indexado desde
# 0 = relativo 1: el absoluto no cabe aqui porque no se marca.
#
# EL 3 ES WORK_SPACES, copiado a mano: el tamano de un array de .msg no admite
# una constante. Si cambia alla arriba tiene que cambiar aqui en el mismo
# cambio, porque nada lo comprueba ni en compilacion ni en ejecucion.
bool[3] work_space_set
