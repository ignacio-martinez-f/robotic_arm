# One small incremental move. Published by input_router at stick rate while the
# operator holds a direction; motion_controller applies it.
#
# WHY INCREMENTS AND NOT A VELOCITY COMMAND
#   A velocity command has to be kept alive: if the link drops, the arm keeps
#   moving until a watchdog notices. A step carries no state to keep alive, so
#   losing the next message simply means the arm stops where it is. Sent fast
#   enough, a run of small steps reads as continuous motion to the operator.
#
# It is a topic, not an action: single steps are throwaway. Dropping one during
# a jog is invisible to the operator, who is watching the arm and correcting
# with the stick anyway.
#
# SATURATION IS THE RECEIVER'S JOB. The stick emits faster than a step can be
# planned and executed, so motion_controller DISCARDS any step that arrives
# while one is still running. Queueing them would keep the arm moving after the
# stick is released, which is the exact failure this design avoids.

std_msgs/Header header    # header.frame_id is the frame the step is expressed in:
                          #   base_link    -> absolute, world-aligned jogging
                          #   end_efector  -> relative, along the tool axis
                          #   <tool frame> -> follows whatever tool is fitted
                          # TF does the conversion, so changing tools changes the
                          # jog behaviour without touching any code.

# FROZEN 2026-08-30, SPACE_CYLINDRICAL and SPACE_SPHERICAL. input_router took
# rho, phi, r and theta out of the jog vocabulary, so nothing publishes them
# any more, and a step that reaches motion_controller in either space is
# refused rather than read as cartesian. The numbers stay reserved -- the
# paragraph under the fields says what they were for -- and the long reason for
# the freeze is in input_router's CONGELADO block.
uint8 SPACE_CARTESIAN=0   # linear = dx, dy, dz            [m, m, m]
uint8 SPACE_JOINT=1       # joint_delta below, one joint at a time
uint8 SPACE_CYLINDRICAL=2 # linear = d_rho, d_phi, dz       [m, rad, m]
uint8 SPACE_SPHERICAL=3   # linear = d_r, d_theta, d_phi    [m, rad, rad]
uint8 space

# --- Translation, read according to space ---
geometry_msgs/Vector3 linear     # see the space constants for the units
geometry_msgs/Vector3 angular    # [rad] rotation of the TCP, always roll/pitch/yaw

# --- Joint jog (SPACE_JOINT) ---
float64[] joint_delta            # [rad] one entry per joint, mostly zeros

# WHY CURVILINEAR SPACES ARE WORTH HAVING HERE
#   base_link sits ON the waist axis, so the cylindrical angle phi IS rotation
#   about that axis: jogging in phi swings the arm the way the shoulder actually
#   moves, rho extends and retracts it, and z raises it. Those three match the
#   gestures an operator has in mind, and each is cheap for the mechanism.
#   Spherical adds r, which approaches or backs off along the line of reach.
#
#   They are defined about the BASE, not the tool: a cylinder hanging off the
#   TCP would describe nothing useful. motion_controller refuses a curvilinear
#   step asked for in a tool frame rather than computing something meaningless.
#
#   Near the axis the angle degenerates: with rho small, a given d_phi moves the
#   TCP by rho*d_phi, so jogging in phi fades out rather than misbehaving. The
#   radius is clamped at zero, since a negative rho is the same point mirrored
#   half a turn away and would make the arm jump.

# Step size is already baked into the fields above. input_router scales it with
# how far the stick is pushed, so a light touch gives fine steps and a full
# deflection gives coarse ones, without the operator switching step size by hand.
