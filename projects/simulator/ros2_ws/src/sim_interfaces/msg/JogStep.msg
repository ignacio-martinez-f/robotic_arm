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

uint8 SPACE_CARTESIAN=0   # linear/angular below, resolved through IK
uint8 SPACE_JOINT=1       # joint_delta below, one joint at a time
uint8 space

# --- Cartesian jog (SPACE_CARTESIAN) ---
geometry_msgs/Vector3 linear     # [m]   translation of the TCP
geometry_msgs/Vector3 angular    # [rad] rotation of the TCP

# --- Joint jog (SPACE_JOINT) ---
float64[] joint_delta            # [rad] one entry per joint, mostly zeros

# Step size is already baked into the fields above. input_router scales it with
# how far the stick is pushed, so a light touch gives fine steps and a full
# deflection gives coarse ones, without the operator switching step size by hand.
