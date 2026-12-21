// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What the window needs to know, already digested.
//
// The bridge does not hand raw ROS messages to the panels: it hands THESE. A
// panel that received a JointState would have to know that positions come in
// radians, that `name` and `position` may differ in length, and that they must
// be matched against /arm_fault to know whether a joint is in trouble. That is
// the bridge's job; what reaches the panel is already in degrees and paired.
//
// REGISTERED AS METATYPES
//   They travel by signal between threads, so the bridge constructor registers
//   them as metatypes. Unregistered, Qt drops the call with a warning and the
//   panel stays still without anything blowing up.

#ifndef BARC_GUI__READINGS_HPP_
#define BARC_GUI__READINGS_HPP_

#include <cstdint>

#include <QMetaType>
#include <QString>
#include <QVector>

namespace barc_gui
{

/// A joint: where it is and what the arm said about its encoder.
struct JointReading
{
  QString name;
  double degrees {0.0};
  /// What the arm reported about THIS joint. `false` does not mean "good": it
  /// means "nobody has said anything about it", which is all that is known.
  bool has_fault {false};
  uint8_t fault {0};
};

/// A node of the system and its last heartbeat.
struct NodeReading
{
  QString name;
  uint8_t state {0};
  QString detail;
  /// Not alive: a node that has beaten and stopped, which stays on the list
  /// rather than vanish just when it starts to matter, or a known node that
  /// never beat.
  bool alive {false};
  /// Not alive yet, but already in the ROS graph: the process is up and the
  /// node is being built, and its first heartbeat has not arrived. What a
  /// node that joins -- the pad switched on, a clock node restarted -- shows
  /// for the seconds it takes.
  bool starting {false};
  /// One of the nodes the system cannot work without (`core_nodes`, the
  /// launcher's list for the watchdog).
  bool core {false};
  /// Heard in this session. A core node heard and gone quiet is DOWN; one
  /// never heard is only not there yet.
  bool heard {false};
};

/// One pose as the screen shows it.
struct PoseReading
{
  double x {0.0}, y {0.0}, z {0.0};        // mm
  double rx {0.0}, ry {0.0}, rz {0.0};     // degrees
};

/// Where the arm is, in the three systems: mode_manager's /arm_position.
/**
 * Computed THERE, not here: the zeros are mode_manager's, and every interface
 * has to show the same numbers. This window only converts units.
 */
struct TcpReading
{
  /// False while nothing has arrived, or nothing recent. Not a fault to
  /// report: the screen shows dashes and that is enough.
  bool valid {false};
  /// The TF frame WPos is read in: machine_zero or work_N.
  QString reference;
  PoseReading bpos;     ///< the TCP, from base_link
  PoseReading mpos;     ///< the flange (FCP), from the machine zero
  PoseReading wpos0;    ///< the TCP, from WPos0's zero: the TCP at HOME
  PoseReading wpos;     ///< the TCP, from the active zero and along its axes
  /// The active space: 0 = WPos0, 1..3 = WPos N.
  int space {0};
  /// False when the active relative space has no zero.
  bool wpos_valid {false};
  /// The fitted tool; empty with none, and then the TCP is the flange.
  QString tool;
};

using JointReadings = QVector<JointReading>;
using NodeReadings = QVector<NodeReading>;

/// One encoder of the real arm, from /arm_encoders (arm_interfaces/EncoderState).
/**
 * The SENSOR, not the joint: its own angle minus its zero, which on J4 and J6
 * sits on the motor and not on the joint's output. /joint_states stays the
 * arm's position; this is what "Set zero" changes.
 */
struct EncoderReading
{
  QString name;            ///< the joint it belongs to: joint_names[index]
  double degrees {0.0};
  /// EncoderState.valid's bit for it: a clear bit means the angle is nothing.
  bool valid {false};
  /// Its control mode (arm_interfaces, contract version 3): EncoderState.closed_loop's bit,
  /// configured closed loop on the board; and closed_active's, running
  /// closed loop now (configured closed, the encoder reading and its zero
  /// saved). Configured closed and not running closed: it runs open loop
  /// until both are there.
  bool closed_loop {false};
  bool closed_active {false};
};

/// Every encoder, in joint order. Empty: nothing recent (no real arm, the
/// port not CONNECTED, or no /arm_encoders for `encoder_timeout`).
using EncoderReadings = QVector<EncoderReading>;

/// Whether the real arm may be armed: /arm_readiness (barc_interfaces/ArmReadiness).
/**
 * Published by arm_control only on USB and WiFi; the screen shows it only
 * there. `reason` and `firmware` come in English, as arm_control writes them.
 */
struct ReadinessReading
{
  /// False until the first message: nothing known yet.
  bool received {false};
  bool firmware_known {false};
  bool contract_ok {false};
  QString firmware;
  int contract_version {0};
  int contract_expected {0};
  /// The failing checks by name: can, node, encoders, drivers, tilt, config,
  /// stop (or "check N" for a bit nobody named yet).
  QVector<QString> checks;
  /// The drivers energised as the firmware reports them, bit j = joint_(j+1).
  uint8_t drives {0};
  bool ready {false};
  QString reason;
};

/// One entry of the second row of the link panel: a world, a serial port, the
/// WiFi network this computer is on. It is a LinkOption already turned into
/// Qt: what link_manager found on this computer. It is chosen, not typed, and
/// what goes back in `connect` is `value`, never `text`.
struct PortOption
{
  QString value;          // what travels in connect
  QString text;          // what is read
  bool available {true};
  QString reason;         // why not, when not
  int signal_dbm {0};      // the WiFi link's signal; 0 = unknown
};

/// The port and its phase, as link_manager publishes them on /link_state.
/**
 * The screen decides none of this: it paints it. The enumerators carry the
 * values of LinkState's constants (PORT_NONE, SIM, USB, WIFI and PHASE_*)
 * under their own names, without the prefix; CLOSING is PHASE_DISCONNECTING.
 * Converting is copying and not translating.
 *
 * What goes per port (available, reason, options, default_label, help) is
 * indexed like LinkState.ports: position = port - 1, that is 0 SIM, 1 USB,
 * 2 WIFI. The three are always there, available or not, so that the ones that
 * are not can be shown in grey with their reason.
 */
struct PortState
{
  enum Port : uint8_t {NONE = 0, SIM = 1, USB = 2, WIFI = 3};
  enum Phase : uint8_t
  {
    NO_PORT = 0, CONNECTING = 1, CONNECTED = 2, LINK_LOST = 3,
    CLOSING = 4, FAILED = 5
  };
  static constexpr int kPorts = 3;
  /// The position of a port in the arrays below, or -1 if it is none.
  static int index(uint8_t p) {return (p >= SIM && p <= WIFI) ? p - 1 : -1;}

  uint8_t port {NONE};
  uint8_t phase {NO_PORT};
  uint8_t attempt {0};
  /// The M of "attempt N of M": LinkState.max_attempts, the link_manager
  /// parameter as it is. A number written here would lie the day someone
  /// changed the parameter.
  uint8_t max_attempts {0};
  QString detail;
  /// What THIS computer can offer for each port, and why not.
  bool available[kPorts] {false, false, false};
  QString reason[kPorts];
  /// The second level. Per port, the options there are, what the default one
  /// is called, and a help line already written.
  QVector<PortOption> options[kPorts];
  QString default_label[kPorts];
  QString help[kPorts];
  /// The simulator worlds folder (LinkState.ports[0].folder), which the
  /// Folder... button opens in the file browser without going through the gate.
  QString folder;
  /// The option the current port was opened with, ALREADY RESOLVED by
  /// link_manager: opened with the default one, it carries its name
  /// ("arm_world.sdf"), not an empty string. Empty only with no port, or with a
  /// stack adopted at startup, whose option nobody told link_manager.
  QString active_option;
};

/// One control of the pad and what it does now: a ControllerBinding in Qt.
struct PadBinding
{
  QString control;        // "A", "PAD_UP", "STICK_L", "L1 / R1"...
  QString action;         // empty for a control reported, not bound
  QString label;          // gamepad_driver's words, in English or the profile's
};

/// What the pad does right now, from /controller_bindings.
struct PadState
{
  /// False until the first message: nothing known yet.
  bool received {false};
  QString profile;        // idle, teach, auto, estop, alarm
  uint8_t for_mode {0};
  bool armed {false};
  double disarm_in {0.0}; // s
  double speed {1.0};     // multiplier on the stick steps
  uint8_t space {0};      // JogStep.SPACE_*
  QString pad;            // the device's name; empty: none found
  QString layout;         // the table it is read with: glap, xbox_bt...
  QVector<PadBinding> bindings;
};

/// Where the tip is at one step of the teaching draft, in the base frame.
struct StepPosition
{
  /// False for a tool step, for a point written as a pose, and for a taught
  /// point the kinematics has not answered for yet.
  bool known {false};
  double x {0.0}, y {0.0}, z {0.0};      // m
};

/// One per step of the draft, in its order.
using TeachPositions = QVector<StepPosition>;

/// The pad's controls as they are now, in the canonical order gamepad_driver
/// republishes them in (/gamepad_driver/joy), whatever the pad.
struct PadInput
{
  QVector<float> axes;
  QVector<int> buttons;
};

}  // namespace barc_gui

Q_DECLARE_METATYPE(barc_gui::PadState)
Q_DECLARE_METATYPE(barc_gui::TeachPositions)
Q_DECLARE_METATYPE(barc_gui::PadInput)
Q_DECLARE_METATYPE(barc_gui::JointReadings)
Q_DECLARE_METATYPE(barc_gui::NodeReadings)
Q_DECLARE_METATYPE(barc_gui::TcpReading)
Q_DECLARE_METATYPE(barc_gui::PortState)
Q_DECLARE_METATYPE(barc_gui::EncoderReadings)
Q_DECLARE_METATYPE(barc_gui::ReadinessReading)

#endif  // BARC_GUI__READINGS_HPP_
