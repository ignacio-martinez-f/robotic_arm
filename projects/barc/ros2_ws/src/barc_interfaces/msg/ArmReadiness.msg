# Whether the real arm may be armed, and why not. Published by arm_control
# on /arm_readiness, latched (TRANSIENT_LOCAL depth 1), on every change.
# Only arm_control talks to the firmware; mode_manager reads this to refuse
# the arming (enable) with the reason, and the GUI shows it in the Status
# tab. With the simulator nobody publishes it, and nothing waits for it.
#
# From the firmware's arm_interfaces/FirmwareInfo (who it is, the contract
# version) and arm_interfaces/ExecStatus (the arming checklist, the drives).

std_msgs/Header header

bool firmware_known       # the firmware has said who it is this session
bool contract_ok          # its contract version is this BARC's
string firmware           # e.g. "PCB-Central 0.1.0 mock, USB, contract 3";
                          # empty until known
uint16 contract_version   # the firmware's, 0 until known
uint16 contract_expected  # this BARC's (arm_interfaces/FirmwareInfo.CONTRACT_VERSION)

string[] checks_failed    # the arming checklist's failing checks, named
                          # (can, node, encoders, drivers, tilt, config,
                          # stop, or "check N" for one this BARC does not
                          # know); empty when every check passes
uint8 stop                # the firmware's stop sources, as ExecStatus.stop
                          # reports them (arm_interfaces' STOP_* bits; 0
                          # while the status is not fresh). mode_manager
                          # latches a silent stop (STOP_HOST_SILENT,
                          # STOP_CAN_SILENT) like any other stop
uint8 drives              # the drivers energised, as the firmware reports
                          # them (bit j = joint_(j+1))

bool ready                # firmware_known and contract_ok and no failing
                          # check: the arm may be armed
string reason             # why not, for the operator, in English; empty
                          # when ready
