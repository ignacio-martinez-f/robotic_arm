# Each joint's control mode: open loop (the steps alone) or closed loop (a
# PID on its encoder corrects the steps). Host -> firmware, topic
# ~/control_mode, RELIABLE. Contract version 3.
#
# BARC sends it from the Status tab's Advanced section (its own box), through
# input_router's door like every command. The board owns its configuration:
# the mode is saved in its flash (the `closed_loop` key of the console) and
# runs from then on, also after a reboot. BARC decides when it is allowed;
# the firmware obeys it unless the arm is moving (a flash write would hold
# its steps back); what it did is reported in
# EncoderState.mode_seq and mode_result, and the modes in its closed_loop
# (configured) and closed_active (running) masks.

uint8 closed_mask         # bit j (0..5): joint j+1 closed loop; clear: open loop
uint32 seq                # grows with every order; the same seq again is
                          # the same order, a lower one is ignored
