# Who the arm's firmware is: the board, its version, the contract it was
# built with and the transport its session married. Firmware -> host, topic
# ~/firmware_info of the firmware's node, RELIABLE and TRANSIENT_LOCAL depth
# 1 (latched), published when each session opens.
#
# THE CONTRACT'S VERSION. CONTRACT_VERSION below is this package's version
# of the contract, raised whenever test/test_contract.py changes. The host
# compares it with contract_version, the one the firmware was built with:
# the micro-ROS agent matches topics by type name only, so a firmware of
# another version connects and reads the layout wrong. BARC refuses to arm
# a firmware whose contract_version differs, or that has not said who it is,
# and says why.

uint16 CONTRACT_VERSION=2

uint8 BOARD_CENTRAL=1     # PCB-Central, the ESP32-P4
uint8 board

uint8 VARIANT_HW=1        # drives the arm
uint8 VARIANT_MOCK=2      # no drivers, no CAN: plays the ring as its joint
                          # states (projects/barc/firmware, decision 10)
uint8 variant

uint8 version_major       # the board's own version, X.Y.Z (central-vX.Y.Z),
uint8 version_minor       # independent of BARC's
uint8 version_patch

uint16 contract_version   # CONTRACT_VERSION as the firmware was built with it

uint8 TRANSPORT_USB=1     # the session married UART0 at boot
uint8 TRANSPORT_WIFI=2    # the session married the board's access point
uint8 transport

uint16 can_protocol_version  # the CAN protocol the central speaks to the
                             # node (firmware/common/can_protocol.h); 0 in
                             # the mock
