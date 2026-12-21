// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The ROS node of the GUI: the only place where Qt and ROS touch.
//
// WHY IT EXISTS
//   Qt and rclcpp each have their own thread and neither may reach into the
//   other. Everything that crosses that line goes one of two ways and no other:
//
//     ROS  -> Qt    a Qt signal, emitted from the ROS callback
//     Qt   -> ROS   a request in a queue, drained by a timer
//
//   Signals are thread safe by construction: Qt queues them on the GUI thread.
//   The queue in the other direction exists for the same reason in reverse --
//   EVERY rclcpp call happens on the executor thread, never on the Qt one.
//   Calling rclcpp from Qt seems to work and then stalls the node under load.
//   The few members the two threads share carry a mutex or are atomic (see
//   their declarations).
//
// WHAT IT READS (all in the constructor, bridge.cpp)
//   /system_state (latched)         -> stateReceived, connection watch
//   /ui/event_log                   -> eventReceived
//   /active_alarms (latched)        -> alarmsChanged
//   /arm_position                   -> kept; tcpChanged at the readout rate
//   /joint_states                   -> kept; jointsChanged at the readout rate
//   /arm_fault                      -> kept; paired with the joints
//   /arm_encoders                   -> kept; encodersChanged at the readout rate
//   /arm_readiness (latched)        -> readinessChanged
//   /node_heartbeat                 -> kept; nodesChanged at the readout rate
//   /link_state (latched)           -> portChanged, sessionStarted
//   /routine_catalogue, /playback_state, /routine_values (latched)
//                                   -> catalogueChanged, playbackChanged,
//                                      routineValuesChanged
//   /controller_bindings (latched)  -> padChanged
//   `joy_topic` (/gamepad_driver/joy, best effort) -> padInput
//   /gamepad_driver/ui_request      -> padRequest
//   /tool_state, /tool_library (latched) -> toolChanged, toolLibraryChanged
//   /teach_state (latched)          -> teachChanged, then locateTeach
//   The names of the nodes in the ROS graph, once a second.
//
// WHAT IT CALLS
//   input_router/ui_action (TriggerAction), `action_service`: every order of
//     the window, through `request()` and its queue.
//   barc_translator/translate (Translate), `translate_service`: foreign text,
//     in batches, from `flushTranslations()`.
//   routine_manager/load_routine (LoadRoutine), `load_routine_service`: a
//     routine's steps, one at a time, from `drainLoads()`.
//   /compute_fk (moveit_msgs GetPositionFK), `fk_service`: where the tip is at
//     each taught point of the draft (`locateTeach`).
//
// WHAT IT PUBLISHES
//   Nothing. The node has no publisher and offers no service.
//
// WHAT IT DOES NOT DO
//   It decides nothing: stop, mode, zeros and tool live in nodes that are not
//   restarted with the port. It does not read TF (see `tf_`): the tip comes
//   from /arm_position, computed by mode_manager. It does not wait for the
//   answer of an order to show a result (see the next section).
//
// WHERE THINGS ARE (one class, several files)
//   bridge.cpp              constructor: every parameter, subscription, client
//                           and timer
//   bridge_teach.cpp        locateTeach, emitTeachLocated
//   bridge_port.cpp         onPort, convertPort, clearReadings, port,
//                           openWorldsFolder
//   bridge_readings.cpp     the readings sent at the readout rate: joints,
//                           encoders, nodes, TCP
//   bridge_translation.cpp  text, setLanguage, flushTranslations
//   bridge_requests.cpp     state and event callbacks, connection watch, the
//                           order queue, the routine loads, `localLine`
//   readings.hpp            the types the signals carry
//
// CROSS-THREAD SIGNALS NEED THEIR TYPES REGISTERED
//   A signal that crosses threads needs its type registered with
//   `qRegisterMetaType`, or Qt drops the call with a runtime warning and the
//   panel stands still without anything blowing up. They are registered in
//   the constructor.
//
// IT REPORTS WHAT THE SYSTEM SAYS, NOT WHAT IT ASKED FOR
//   `ui_action` answers "dispatched", not "done": the calls behind it are not
//   awaited, so a success means the request went out. A screen that took that
//   as confirmation would show a routine running that was rejected or -- the
//   dangerous one -- would say STOPPED for having sent a stop that never
//   arrived.
//
// ONE CONNECTION IS ONE SESSION
//   This interface is not restarted with the port, and it keeps readings that
//   belong to the port in use. `clearReadings()` forgets exactly these: the
//   last /joint_states, the last /arm_fault, the last /arm_encoders (and its
//   time) and the TF buffer's dynamic transforms. It runs when `session` in
//   /link_state changes and when the phase leaves CONNECTED. A change of
//   session also drops the heartbeats of the nodes not in `known_nodes` and
//   emits `sessionStarted`, which the view uses for RViz's `resetTime()`.
//   /arm_position and /arm_readiness are not cleared: the TCP is cut by phase
//   and by age (see below), and /arm_readiness is published once per change,
//   so one that arrived just before the new session would be lost for good.
//   What is a decision (stop, mode, zeros, tool) does not live here: it lives
//   in nodes that are not restarted either, precisely so that it survives.
//
//   Outside CONNECTED the joints, the encoders and the TCP show dashes: whatever
//   was held belongs to an arm nobody is talking to, and showing it as valid
//   would be a lie. The TCP also shows dashes when the last /arm_position is
//   older than a second. Expiring the joints after a second without
//   /joint_states would not be enough: on Close, Gazebo keeps publishing until
//   the stack comes down, so for a few seconds expiry would show live-looking
//   numbers from a port that is already closing.
//
// READING ROUTINES DOES NOT GO THROUGH THE DOOR
//   input_router is there so that two hands cannot command the arm at once.
//   Reading a routine cannot move it, so the Routines tab reads the way this
//   bridge already reads /system_state: /routine_catalogue and /playback_state
//   by subscription, and a routine's steps straight from routine_manager's
//   load_routine. Running, pausing and stopping one still go through
//   `request()`, like every other order.
//
//   One driver by hand, one encoder's zero and the joints' control mode are
//   orders like the rest: the door's `set_driver`, `zero_joint` and
//   `control_mode` (`setDriver`, `zeroJoint`, `setControlMode`), after the
//   window has asked; input_router calls mode_manager's and arm_control's
//   services, which refuse them unless the arm is as they need it.

#ifndef BARC_GUI__BRIDGE_HPP_
#define BARC_GUI__BRIDGE_HPP_

#include <array>
#include <atomic>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include <QObject>
#include <QString>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <moveit_msgs/srv/get_position_fk.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <arm_interfaces/msg/arm_fault.hpp>
#include <arm_interfaces/msg/encoder_state.hpp>
#include <barc_interfaces/msg/active_alarms.hpp>
#include <barc_interfaces/msg/arm_position.hpp>
#include <barc_interfaces/msg/arm_readiness.hpp>
#include <barc_interfaces/msg/controller_bindings.hpp>
#include <barc_interfaces/msg/event_log.hpp>
#include <barc_interfaces/msg/heartbeat.hpp>
#include <barc_interfaces/msg/link_state.hpp>
#include <barc_interfaces/msg/playback_state.hpp>
#include <barc_interfaces/msg/routine_catalogue.hpp>
#include <barc_interfaces/msg/routine_values.hpp>
#include <barc_interfaces/msg/system_state.hpp>
#include <barc_interfaces/msg/teach_state.hpp>
#include <barc_interfaces/msg/tool_library.hpp>
#include <barc_interfaces/msg/tool_state.hpp>
#include <barc_interfaces/srv/load_routine.hpp>
#include <barc_interfaces/srv/set_driver.hpp>
#include <barc_interfaces/srv/translate.hpp>
#include <barc_interfaces/srv/trigger_action.hpp>
#include <barc_interfaces/srv/zero_joint.hpp>

#include "barc_gui/readings.hpp"
#include "barc_gui/texts.hpp"

namespace barc_gui
{

/// The GUI's ROS node, as a QObject the window connects to. Built once by main;
/// the executor spins `node()` on its own thread.
class Bridge : public QObject
{
  Q_OBJECT

public:
  using StateMsg = barc_interfaces::msg::SystemState;
  using EventMsg = barc_interfaces::msg::EventLog;
  using AlarmsMsg = barc_interfaces::msg::ActiveAlarms;
  using CatalogueMsg = barc_interfaces::msg::RoutineCatalogue;
  using PlaybackMsg = barc_interfaces::msg::PlaybackState;
  using ValuesMsg = barc_interfaces::msg::RoutineValues;
  using LoadRoutineSrv = barc_interfaces::srv::LoadRoutine;

  /// Declares the parameters, registers the signal types and creates every
  /// subscription, client and timer (bridge.cpp).
  explicit Bridge(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// The ROS node, for the executor that spins it.
  rclcpp::Node::SharedPtr node() {return node_;}

  /// Ask for something. Called from the Qt thread, run on the ROS one.
  /**
   * Returns nothing on purpose. There is no answer to show: a rejection
   * reaches the operator through the log, and a success shows because the
   * state changes.
   */
  void request(const QString & action, const QString & argument = QString());

  /// Ask routine_manager for a routine's steps. Called from the Qt thread.
  /**
   * The answer comes back as `routineLoaded`, one per name asked for, in order.
   * A name already waiting is not queued twice. Loads go one at a time: the
   * library serves one call at a time anyway, and a tab asking for the whole
   * catalogue would otherwise fire them all at once.
   */
  void loadRoutine(const QString & name);

  /// Energise or de-energise ONE driver by hand: mode_manager's set_driver.
  /**
   * The door's `set_driver jN:on|off`, through `request()`: input_router
   * calls mode_manager's set_driver, which refuses it unless the real arm
   * is armed, still and with no stop; the window has warned first. A
   * refusal comes back as a `log_rejected` line; the success is
   * mode_manager's own line in /ui/event_log.
   */
  void setDriver(int joint, bool on);

  /// Every driver on or off by hand: the door's `set_driver all:on|off`, the
  /// same rules and result as one driver. The system's mode stays DISABLED
  /// with all six energised: energised is not armed.
  void setAllDrivers(bool on);

  /// Make the current position of one encoder its zero: arm_control's
  /// zero_joint. Called from the Qt thread, after an explicit yes.
  /**
   * The door's `zero_joint jN`, through `request()`: input_router calls
   * arm_control's zero_joint, and the firmware's result (up to about 3 s
   * later) is written by arm_control to /ui/event_log. `zeroAnswered` goes
   * out when the door answers, so whoever asked can stop waiting.
   */
  void zeroJoint(int joint);

  /// Each joint's control mode, the whole set: arm_control's set_control_mode.
  /**
   * The door's `control_mode closed:...` (controlModeArgument), through
   * `request()`, after the window asked: bit j of `closed_mask` is joint
   * j+1 in closed loop, a clear bit open loop. arm_control refuses it while
   * the arm is armed or moving, and writes the firmware's result to
   * /ui/event_log; the board's modes come back in /arm_encoders.
   * `controlModeAnswered` goes out when the door answers.
   */
  void setControlMode(unsigned closed_mask);

  /// How `original` is shown in the current language.
  /**
   * Called from the Qt thread while painting, so it does NOT talk to ROS: it
   * looks in the cache and, on a miss, notes the phrase and returns the
   * original. When the translation arrives `translationsReady` is emitted and
   * whoever paints paints again. Waiting here would freeze the window every
   * time the system said something new.
   */
  QString text(const QString & original);

  /// The language foreign text is translated into from now on.
  void setLanguage(Language language);

  /// How long since the last state, or negative if none ever arrived.
  double secondsSinceState() const;

  /// The name of the network the arm is reached on (`arm_network`).
  QString armNetwork() const {return network_;}
  /// The last thing link_manager published on /link_state, converted to Qt.
  PortState port() const;
  /// Opens the simulator's worlds folder in the file manager.
  /**
   * The only thing in the link panel that does NOT go through the door:
   * opening a folder is a desktop matter, not an arm one. The path is not
   * written here: it is the one link_manager publishes in the simulator
   * entry.
   */
  void openWorldsFolder();
  /// The frame everything is measured from, which is also the 3D view's.
  std::string baseFrame() const {return base_frame_;}
  /// The tip frame: where the tool triad is drawn.
  std::string tcpFrame() const {return tcp_frame_;}
  /// How the installation is shut down (`stop_command`). Empty: not offered.
  QString stopCommand() const {return stop_;}
  /// How the installation is restarted (`restart_command`). Empty: not offered.
  QString restartCommand() const {return restart_;}
  /// How the simulator window is opened. Empty: not offered.
  QString gazeboCommand() const {return gazebo_;}
  /// How the pad is switched on and off (`<command> start|stop`). Empty: not
  /// offered.
  QString padCommand() const {return pad_;}
  /// Where the repository's documentation is published, up to the branch:
  /// a path of the repository is appended to it. Empty: not offered.
  QString docsUrl() const {return docs_url_;}
  /// Where the launcher writes its logs. Empty: not known.
  QString logFolder() const {return log_folder_;}
  /// Branch and commit of the tree the interface runs from.
  QString version() const {return version_;}
  /// The project's repository, for About (`repo_url`).
  QString repoUrl() const {return repo_url_;}
  /// The jog steps on offer, in mm (`jog_steps_mm`). They come by parameter
  /// because they depend on the machine -- each joint's reduction and the
  /// driver's microstepping -- and not on this window; see
  /// docs/en/packages/barc_description.md.
  std::vector<double> linearSteps() const {return steps_mm_;}
  /// The jog steps on offer, in degrees (`jog_steps_deg`).
  std::vector<double> angularSteps() const {return steps_deg_;}
  /// The language the window starts in (`language`).
  Language initialLanguage() const {return initial_language_;}

  /// Whether any state ever arrived. Tells "nobody has spoken yet" from
  /// "spoke and went quiet": the bar says different things, and they are.
  bool everConnected() const {return ever_connected_;}

signals:
  /// Every /system_state, and the heartbeat it is republished with.
  void stateReceived(barc_interfaces::msg::SystemState::ConstSharedPtr state);
  /// A line of /ui/event_log, the system's own log.
  void eventReceived(barc_interfaces::msg::EventLog::ConstSharedPtr event);
  /// Emitted when nothing has been heard for a while. The window has to be
  /// able to say "I do not know": showing IDLE because no state arrived would
  /// be the screen inventing the most reassuring answer it has.
  void connectionChanged(bool connected);
  /// A line of the interface's own, with a KEY and arguments instead of
  /// text, so it can be written again when the language changes.
  void ownLine(int level, QString key, QString arg1, QString arg2);
  /// /active_alarms: the alarms raised now. Latched.
  void alarmsChanged(barc_interfaces::msg::ActiveAlarms::ConstSharedPtr alarms);
  /// The joints in degrees, at the readout rate. Empty outside CONNECTED.
  void jointsChanged(barc_gui::JointReadings joints);
  /// The tip from /arm_position, at the readout rate. Not valid outside
  /// CONNECTED or when the last message is older than a second.
  void tcpChanged(barc_gui::TcpReading tcp);
  /// Every node of the system and its last heartbeat, at the readout rate.
  void nodesChanged(barc_gui::NodeReadings nodes);
  /// A new translation arrived: whoever paints foreign text paints again.
  void translationsReady();
  /// /link_state changed: how the arm is being reached and how it is going.
  void portChanged(barc_gui::PortState port);
  /// `session` changed in /link_state: a new session starts. It goes out
  /// BEFORE the `portChanged` of the same message, and both travel through
  /// the Qt queue, so a listener to both sees the session first and then the
  /// phase: the view does its `resetTime()` before turning the model back on.
  void sessionStarted();
  /// /routine_catalogue: the routines in the library, broken files included.
  void catalogueChanged(barc_interfaces::msg::RoutineCatalogue::ConstSharedPtr catalogue);
  /// /playback_state: the routine in progress, whoever started it.
  void playbackChanged(barc_interfaces::msg::PlaybackState::ConstSharedPtr playback);
  /// /routine_values: the running routine's signals and variables, live.
  void routineValuesChanged(barc_interfaces::msg::RoutineValues::ConstSharedPtr values);
  /// The answer to `loadRoutine(name)`. Null when routine_manager is not there or
  /// did not answer within `load_timeout`: the tab says so instead of waiting
  /// on a table that will never fill.
  void routineLoaded(QString name,
    barc_interfaces::srv::LoadRoutine::Response::SharedPtr response);
  /// /controller_bindings: what the pad does right now. Latched, so the map
  /// is right as soon as it opens.
  void padChanged(barc_gui::PadState pad);
  /// /joy: the pad's controls as they are, for the map to light them up. At
  /// most every `pad_input_period`: joy publishes on every change of a stick,
  /// and a map read by eye does not need more.
  void padInput(barc_gui::PadInput input);
  /// /teach_state: the teaching session, its draft and its cursor.
  void teachChanged(barc_interfaces::msg::TeachState::ConstSharedPtr teach);
  /// Where the tip is at each step of the draft, for what is measured
  /// between points: how wide a blend comes out in mm. It follows every
  /// `teachChanged`, at once with what is already known and again when the
  /// kinematics has answered for the rest.
  void teachLocated(barc_gui::TeachPositions positions);
  /// /tool_state: the tool on the arm and its channels. Latched.
  void toolChanged(barc_interfaces::msg::ToolState::ConstSharedPtr tool);
  /// /tool_library: every sheet of the library, and the arm's ports. Latched.
  void toolLibraryChanged(barc_interfaces::msg::ToolLibrary::ConstSharedPtr library);
  /// /arm_encoders: each encoder's own angle, at the readout rate. Empty
  /// outside CONNECTED or when none is recent.
  void encodersChanged(barc_gui::EncoderReadings encoders);
  /// /arm_readiness: whether the real arm may be armed. Latched.
  void readinessChanged(barc_gui::ReadinessReading readiness);
  /// The answer to `zeroJoint(joint)`, or `answered` false when there was
  /// none (no service, no response).
  void zeroAnswered(int joint, bool answered, bool success, QString message);
  /// The door's answer to `setControlMode`, or `answered` false when there
  /// was none. The firmware's own result comes later, in /arm_encoders.
  void controlModeAnswered(bool answered, bool success, QString message);
  /// The pad pressing one of the interface's own buttons: `point_save`,
  /// `point_prev`, `point_next`, `point_go` (gamepad_driver's GUI_ACTIONS).
  void padRequest(QString what);

private:
  /// A /link_state message turned into Qt types; copies, translates nothing.
  static PortState convertPort(const barc_interfaces::msg::LinkState & msg);
  /// /link_state callback: keeps the port, clears the readings on a new
  /// session or on leaving CONNECTED, emits sessionStarted and portChanged.
  void onPort(const barc_interfaces::msg::LinkState & msg);
  /// Forgets what belongs to the port in use: the TF buffer's dynamic part,
  /// the joints, the arm fault and the encoders with their time.
  void clearReadings();
  /// /system_state callback: stamps its time, announces the first message and
  /// every return of the connection, emits stateReceived.
  void onState(StateMsg::ConstSharedPtr msg);
  /// /ui/event_log callback: emits eventReceived.
  void onEvent(EventMsg::ConstSharedPtr msg);
  /// Every 500 ms: declares the connection lost after `state_timeout` s
  /// without a /system_state.
  void watchConnection();
  /// Every 50 ms, on the ROS thread: sends the queued orders to ui_action.
  void drainQueue();
  /// Sends the next queued load when none is out, and gives up on one that
  /// has been out longer than `load_timeout_`.
  void drainLoads();
  /// At the readout rate: emits joints, TCP, nodes and encoders.
  void emitReadings();
  /// Every 200 ms: sends the phrases noted by `text()` to the translator, one
  /// batch at a time.
  void flushTranslations();
  /// The joints in degrees, each paired with the arm fault that names it.
  JointReadings jointReadings() const;
  /// The nodes that beat plus the known ones that never did, with their
  /// alive, starting and core flags.
  NodeReadings nodeReadings() const;
  /// The encoders in degrees; empty outside CONNECTED or older than
  /// `encoder_timeout`.
  EncoderReadings encoderReadings() const;
  /// The last /arm_position in mm and degrees; not valid outside CONNECTED or
  /// when older than a second.
  TcpReading tcpReading() const;
  /// Emits `ownLine`: a line of the interface's own, as a key to translate.
  void localLine(int level, const std::string & key,
    const QString & a1 = QString(), const QString & a2 = QString());
  /// The node's clock in seconds.
  double now() const;

  /// The node, created in the constructor.
  rclcpp::Node::SharedPtr node_;
  // The subscriptions: one per topic of the section WHAT IT READS above.
  rclcpp::Subscription<StateMsg>::SharedPtr sub_state_;
  rclcpp::Subscription<barc_interfaces::msg::ArmPosition>::SharedPtr sub_position_;
  /// The last /arm_position and when it came, guarded: it is written by the
  /// ROS thread and read by the screen's.
  barc_interfaces::msg::ArmPosition last_position_;
  double last_position_time_ {-1.0};
  /// Guards `last_position_` and its time.
  mutable std::mutex position_mutex_;
  rclcpp::Subscription<EventMsg>::SharedPtr sub_event_;
  rclcpp::Subscription<AlarmsMsg>::SharedPtr sub_alarms_;
  rclcpp::Subscription<arm_interfaces::msg::ArmFault>::SharedPtr sub_fault_;
  rclcpp::Subscription<arm_interfaces::msg::EncoderState>::SharedPtr sub_encoders_;
  rclcpp::Subscription<barc_interfaces::msg::ArmReadiness>::SharedPtr sub_readiness_;
  rclcpp::Subscription<barc_interfaces::msg::Heartbeat>::SharedPtr sub_heartbeat_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joints_;
  rclcpp::Subscription<barc_interfaces::msg::LinkState>::SharedPtr sub_link_;
  rclcpp::Subscription<barc_interfaces::msg::ControllerBindings>::SharedPtr sub_bindings_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_joy_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_pad_request_;
  rclcpp::Subscription<barc_interfaces::msg::TeachState>::SharedPtr sub_teach_;
  rclcpp::Subscription<barc_interfaces::msg::ToolState>::SharedPtr sub_tool_;
  rclcpp::Subscription<barc_interfaces::msg::ToolLibrary>::SharedPtr sub_tool_library_;
  /// Asks move_group where the tip is for the draft's taught points, and
  /// emits what is known (teachLocated). Called by the /teach_state callback.
  void locateTeach(barc_interfaces::msg::TeachState::ConstSharedPtr teach);
  /// Emits `teachLocated` with the positions already in the cache.
  void emitTeachLocated();
  /// The kinematics service (`fk_service`).
  rclcpp::Client<moveit_msgs::srv::GetPositionFK>::SharedPtr cli_fk_;
  /// The joints a taught point stores, in its order (`joint_names`); also the
  /// order of the encoders and the names a /arm_fault joint number points to.
  std::vector<std::string> joint_names_;
  // Only touched on the ROS thread: the subscription and the answers run on
  // the same executor. The cache is keyed by the joint values, in microradians:
  // a point is asked for once, however many times the draft is published.
  std::map<std::vector<long long>, std::array<double, 3>> fk_cache_;
  /// The draft whose points `locateTeach` is asking for.
  barc_interfaces::msg::TeachState::ConstSharedPtr located_;
  /// Counts the drafts, to tell the answers of the last one from older ones.
  uint64_t locate_ticket_ {0};
  // Only touched on the ROS thread: the joy callback.
  /// When the last /joy was passed on [s], and the least time between two [s]
  /// (`pad_input_period`).
  double pad_input_sent_ {-1.0};
  double pad_input_period_ {0.03};
  // Arrives on the ROS thread and is read from the Qt one (the folder, on a
  // click).
  mutable std::mutex port_mutex_;
  /// The last /link_state, guarded by `port_mutex_`.
  PortState port_;
  // The session and phase of the last /link_state. Only touched on the ROS
  // thread (the callback and the readings timer run on the same executor),
  // so they carry no lock. They start at "no session" and NO_PORT, like
  // mode_manager: without /link_state nothing is known about the arm to show.
  uint32_t session_ {0};
  uint8_t phase_ {PortState::NO_PORT};
  /// The translator (`translate_service`).
  rclcpp::Client<barc_interfaces::srv::Translate>::SharedPtr cli_translate_;
  /// Fires `emitReadings` at `readout_rate`.
  rclcpp::TimerBase::SharedPtr readings_timer_;
  /// Fires `flushTranslations` every 200 ms.
  rclcpp::TimerBase::SharedPtr translations_timer_;

  // NOT WIRED IN. Nothing looks a transform up in this buffer: the tip on
  // screen comes from /arm_position (last_position_, tcpReading), not from
  // TF. The buffer and its listener are created in the constructor (the
  // listener subscribes to /tf and /tf_static) and the buffer is cleared by
  // clearReadings(). They were meant for reading the tip from TF. Missing: a
  // lookup between `base_frame_` and `tcp_frame_`.
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  /// The frame everything is measured from (`base_frame`).
  std::string base_frame_;
  /// The tip frame (`tcp_frame`), for the kinematics query.
  std::string tcp_frame_;

  /// The last /joint_states. Only touched on the ROS thread, like the next.
  sensor_msgs::msg::JointState::ConstSharedPtr joints_;
  /// The last /arm_fault, or null when it is FAULT_NONE.
  arm_interfaces::msg::ArmFault::ConstSharedPtr arm_fault_;
  // Only touched on the ROS thread, like joints_: the subscription and the
  // readings timer run on the same executor.
  arm_interfaces::msg::EncoderState::ConstSharedPtr encoders_;
  /// When the last /arm_encoders came [s]; -1: none.
  double encoders_time_ {-1.0};
  /// [s] Older than this, the encoders show dashes (`encoder_timeout`).
  double encoder_timeout_ {1.0};
  /// A node's last heartbeat: when it came [s], its state and its detail.
  struct NodeHeartbeat {double seen; uint8_t state; QString detail;};
  /// The last heartbeat of each node, by name. Only touched on the ROS thread.
  std::map<QString, NodeHeartbeat> heartbeats_;
  /// [s] A node silent for longer is not alive (`heartbeat_timeout`).
  double heartbeat_timeout_ {5.0};
  /// Every node that beats, listed even when it never has (`known_nodes`).
  std::vector<std::string> known_nodes_;
  /// The nodes the system cannot work without (`core_nodes`).
  std::vector<std::string> core_nodes_;
  /// The node names in the ROS graph, refreshed every second. Only touched
  /// on the ROS thread, like the heartbeats.
  std::set<QString> graph_;
  /// Refreshes `graph_` every second.
  rclcpp::TimerBase::SharedPtr graph_timer_;

  // The cache is keyed by (text, language): the same phrase in two languages
  // is two entries, and switching language does not invalidate what was
  // already translated into the other.
  mutable std::mutex translation_mutex_;
  /// The translations received, by (text, language).
  std::map<std::pair<QString, Language>, QString> translations_;
  /// The phrases `text()` missed, waiting for the next batch.
  std::set<QString> to_translate_;
  /// True while a batch is out.
  bool translating_ {false};
  /// The language foreign text is translated into.
  Language language_ {Language::ES};
  /// The door: input_router's ui_action (`action_service`).
  rclcpp::Client<barc_interfaces::srv::TriggerAction>::SharedPtr cli_action_;
  /// Fires `drainQueue` and `drainLoads` every 50 ms.
  rclcpp::TimerBase::SharedPtr queue_timer_;
  /// Fires `watchConnection` every 500 ms.
  rclcpp::TimerBase::SharedPtr connection_timer_;

  /// Guards `queue_`: written by the Qt thread, drained by the ROS one.
  std::mutex queue_mutex_;
  /// The orders waiting for the door, as (action, argument).
  std::deque<std::pair<QString, QString>> queue_;

  rclcpp::Subscription<CatalogueMsg>::SharedPtr sub_catalogue_;
  rclcpp::Subscription<PlaybackMsg>::SharedPtr sub_playback_;
  rclcpp::Subscription<ValuesMsg>::SharedPtr sub_values_;
  /// routine_manager's load_routine (`load_routine_service`).
  rclcpp::Client<LoadRoutineSrv>::SharedPtr cli_load_;
  // Filled from the Qt thread, drained on the ROS one.
  std::mutex load_mutex_;
  /// The names waiting to be loaded.
  std::deque<QString> loads_;
  // The load that is out. Only touched on the ROS thread -- the drain timer
  // and the answer run on the same single-threaded executor -- so no lock.
  // The ticket tells an answer that arrives after its timeout from the one
  // being waited for.
  QString load_name_;
  /// When the load in flight was sent [s]; -1: none is out.
  double load_sent_ {-1.0};
  /// Counts the loads sent, to tell a late answer from the awaited one.
  uint64_t load_ticket_ {0};
  /// [s] How long a load may take (`load_timeout`).
  double load_timeout_ {3.0};

  /// Whether /system_state is arriving. Only the executor touches it.
  bool connected_ {false};
  // These two are written by the ROS thread (onState) and read by the Qt one
  // (secondsSinceState, everConnected) once per reading. Without atomic they
  // would be a data race: on x86 it does not show, but it is undefined
  // behaviour. connected_ does not need it: only the executor touches it.
  /// Whether any /system_state ever arrived.
  std::atomic<bool> ever_connected_ {false};
  /// When the last /system_state arrived [s].
  std::atomic<double> last_state_time_ {0.0};
  /// [s] Without a /system_state for longer, the connection is lost
  /// (`state_timeout`).
  double state_timeout_ {3.0};

  // The parameters the window reads back through the getters above.
  QString network_;
  QString stop_;
  QString restart_;
  QString gazebo_;
  QString pad_;
  QString docs_url_;
  QString log_folder_;
  QString version_;
  QString repo_url_;
  std::vector<double> steps_mm_;
  std::vector<double> steps_deg_;
  Language initial_language_ {Language::ES};
};

}  // namespace barc_gui

Q_DECLARE_METATYPE(barc_interfaces::msg::SystemState::ConstSharedPtr)
Q_DECLARE_METATYPE(barc_interfaces::msg::EventLog::ConstSharedPtr)
Q_DECLARE_METATYPE(barc_interfaces::msg::ActiveAlarms::ConstSharedPtr)
Q_DECLARE_METATYPE(barc_interfaces::msg::RoutineCatalogue::ConstSharedPtr)
Q_DECLARE_METATYPE(barc_interfaces::msg::PlaybackState::ConstSharedPtr)
Q_DECLARE_METATYPE(barc_interfaces::msg::RoutineValues::ConstSharedPtr)
Q_DECLARE_METATYPE(barc_interfaces::msg::TeachState::ConstSharedPtr)
Q_DECLARE_METATYPE(barc_interfaces::msg::ToolState::ConstSharedPtr)
Q_DECLARE_METATYPE(barc_interfaces::msg::ToolLibrary::ConstSharedPtr)
Q_DECLARE_METATYPE(barc_interfaces::srv::LoadRoutine::Response::SharedPtr)

#endif  // BARC_GUI__BRIDGE_HPP_
