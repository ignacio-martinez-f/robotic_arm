// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Bridge constructor: every parameter, subscription, client and timer of
// the GUI's node. The rest of the class is in bridge_teach.cpp,
// bridge_port.cpp, bridge_readings.cpp, bridge_translation.cpp and
// bridge_requests.cpp.

#include "barc_gui/bridge.hpp"

#include <algorithm>
#include <chrono>
#include <string>
#include <utility>
#include <vector>

namespace barc_gui
{

namespace
{
// The same latching the rest of the system uses for what must be readable by
// a late joiner: whoever opens later still learns what was already going on.
rclcpp::QoS latched()
{
  rclcpp::QoS qos(rclcpp::KeepLast(1));
  qos.reliable().transient_local();
  return qos;
}
}  // namespace

// Registers the signal types, declares and reads the parameters, and wires
// every topic and service of bridge.hpp (WHAT IT READS, WHAT IT CALLS).
Bridge::Bridge(const rclcpp::NodeOptions & options)
{
  // Without this, a signal that crosses threads is dropped with a warning and
  // the panel stands still without anything blowing up.
  qRegisterMetaType<barc_interfaces::msg::SystemState::ConstSharedPtr>(
    "barc_interfaces::msg::SystemState::ConstSharedPtr");
  qRegisterMetaType<barc_interfaces::msg::EventLog::ConstSharedPtr>(
    "barc_interfaces::msg::EventLog::ConstSharedPtr");
  qRegisterMetaType<barc_interfaces::msg::ActiveAlarms::ConstSharedPtr>(
    "barc_interfaces::msg::ActiveAlarms::ConstSharedPtr");
  qRegisterMetaType<barc_gui::JointReadings>("barc_gui::JointReadings");
  qRegisterMetaType<barc_gui::NodeReadings>("barc_gui::NodeReadings");
  qRegisterMetaType<barc_gui::TcpReading>("barc_gui::TcpReading");
  qRegisterMetaType<barc_gui::PortState>("barc_gui::PortState");
  qRegisterMetaType<barc_interfaces::msg::RoutineCatalogue::ConstSharedPtr>(
    "barc_interfaces::msg::RoutineCatalogue::ConstSharedPtr");
  qRegisterMetaType<barc_interfaces::msg::PlaybackState::ConstSharedPtr>(
    "barc_interfaces::msg::PlaybackState::ConstSharedPtr");
  qRegisterMetaType<barc_interfaces::msg::RoutineValues::ConstSharedPtr>(
    "barc_interfaces::msg::RoutineValues::ConstSharedPtr");
  qRegisterMetaType<barc_interfaces::srv::LoadRoutine::Response::SharedPtr>(
    "barc_interfaces::srv::LoadRoutine::Response::SharedPtr");
  qRegisterMetaType<barc_interfaces::msg::TeachState::ConstSharedPtr>(
    "barc_interfaces::msg::TeachState::ConstSharedPtr");
  qRegisterMetaType<barc_interfaces::msg::ToolState::ConstSharedPtr>(
    "barc_interfaces::msg::ToolState::ConstSharedPtr");
  qRegisterMetaType<barc_interfaces::msg::ToolLibrary::ConstSharedPtr>(
    "barc_interfaces::msg::ToolLibrary::ConstSharedPtr");
  qRegisterMetaType<barc_gui::PadState>("barc_gui::PadState");
  qRegisterMetaType<barc_gui::TeachPositions>("barc_gui::TeachPositions");
  qRegisterMetaType<barc_gui::PadInput>("barc_gui::PadInput");
  qRegisterMetaType<barc_gui::EncoderReadings>("barc_gui::EncoderReadings");
  qRegisterMetaType<barc_gui::ReadinessReading>("barc_gui::ReadinessReading");

  node_ = std::make_shared<rclcpp::Node>("barc_gui", options);

  // Relative, like input_router's own clients: resolved against this node's
  // namespace, the door and the translator are found inside one as well as
  // outside it.
  node_->declare_parameter<std::string>("action_service", "input_router/ui_action");
  node_->declare_parameter<double>("state_timeout", 3.0);
  node_->declare_parameter<std::string>("language", "es");
  node_->declare_parameter<std::string>("arm_network", "ArmNet");
  // How this installation is shut down and restarted. Empty: not offered. An
  // installation that has not said how it shuts down must not be guessed.
  node_->declare_parameter<std::string>("stop_command", "");
  node_->declare_parameter<std::string>("restart_command", "");
  node_->declare_parameter<std::string>("gazebo_gui_command", "");
  node_->declare_parameter<std::string>("gamepad_command", "");
  // For the File and Help menus: where the documentation is published, the
  // folder the logs are written to, and the version shown in About. The
  // documentation is the published one, not the copy on this disk: it is
  // the one kept up to date, and the one anybody can be sent to. Empty: the
  // entry is not offered, or About says it is not known.
  node_->declare_parameter<std::string>("docs_url", "https://github.com/ignacio-martinez-f/robotic_arm/blob/main");
  node_->declare_parameter<std::string>("log_folder", "");
  node_->declare_parameter<std::string>("version", "");
  // The project's repository, for About. The launcher passes the tree's
  // `origin`; this default is for a GUI started by hand.
  node_->declare_parameter<std::string>(
    "repo_url", "https://github.com/ignacio-martinez-f/robotic_arm");
  // THE STEPS ON OFFER, and only those. A continuous step lets anyone ask for
  // 0.01 mm and this arm cannot give it: its resolution is one driver
  // microstep, and J1 -- the lowest reduction and the longest lever -- moves
  // the tip the most per microstep. The estimate per joint is in
  // docs/en/packages/barc_description.md.
  //
  // They are parameters because they depend on the machine's reductions and
  // the driver's microstepping, not on the code. The angular list starts at
  // 0.25 because of J6, which is direct drive and has the coarsest angle per
  // microstep (same file).
  node_->declare_parameter<std::vector<double>>(
    "jog_steps_mm", {0.5, 1.0, 5.0, 10.0, 50.0, 100.0});
  node_->declare_parameter<std::vector<double>>(
    "jog_steps_deg", {0.25, 0.5, 1.0, 5.0, 10.0, 45.0, 90.0});
  node_->declare_parameter<std::string>("translate_service", "barc_translator/translate");
  // Where the tip is measured from and to. Parameters because the bench and
  // the simulator may not name their frames the same.
  node_->declare_parameter<std::string>("base_frame", "base_link");
  // The name comes from the URDF exactly as written there, typo included: it
  // is the frame's real name, and "fixing" it here would leave it unfound.
  node_->declare_parameter<std::string>("tcp_frame", "tcp");
  // How often the continuous readouts repaint. 10 Hz: faster is not
  // noticeable, and slower shows the jump when the arm moves.
  node_->declare_parameter<double>("readout_rate", 10.0);
  node_->declare_parameter<double>("heartbeat_timeout", 5.0);
  // Every node of the system that beats, so the list of nodes shows the ones
  // not running as well: a node that never started has no heartbeat to be
  // listed by. The interface itself is not here: it does not beat, and it is
  // the one showing the list.
  node_->declare_parameter<std::vector<std::string>>("known_nodes", {
      "mode_manager", "system_watchdog", "link_manager", "input_router",
      "motion_controller", "routine_manager", "tool_manager", "gamepad_driver",
      "barc_translator"});
  // The nodes the system cannot work without: the same list the launcher
  // gives the watchdog as its core (APP_NODES in launch_barc.sh). One of them
  // gone quiet is shown DOWN, in red, and not merely inactive.
  node_->declare_parameter<std::vector<std::string>>("core_nodes", {
      "mode_manager", "link_manager", "motion_controller", "input_router"});
  node_->declare_parameter<std::string>("load_routine_service", "routine_manager/load_routine");
  // [s] How long a routine's steps may take to arrive. routine_manager answers in
  // milliseconds; past this it is not there, and the tab says so.
  node_->declare_parameter<double>("load_timeout", 3.0);
  // The pad, for Help > Pad map: gamepad_driver's copy of /joy, in the
  // canonical order whatever the pad (not joy_node's raw one, whose indices
  // are each model's own).
  node_->declare_parameter<std::string>("joy_topic", "/gamepad_driver/joy");
  // The kinematics, to turn a taught point's joint values into where the tip
  // is: move_group's own service, the one motion_controller uses. Reading,
  // like load_routine: it does not go through the door. The joints are the
  // ones a taught point stores, in its order.
  node_->declare_parameter<std::string>("fk_service", "/compute_fk");
  node_->declare_parameter<std::vector<std::string>>("joint_names", {
      "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"});
  node_->declare_parameter<double>("pad_input_period", 0.03);
  // [s] An /arm_encoders older than this shows dashes. The firmware sends it
  // at 5 Hz.
  node_->declare_parameter<double>("encoder_timeout", 1.0);

  state_timeout_ = node_->get_parameter("state_timeout").as_double();
  load_timeout_ = node_->get_parameter("load_timeout").as_double();
  pad_input_period_ = node_->get_parameter("pad_input_period").as_double();
  heartbeat_timeout_ = node_->get_parameter("heartbeat_timeout").as_double();
  encoder_timeout_ = node_->get_parameter("encoder_timeout").as_double();
  known_nodes_ = node_->get_parameter("known_nodes").as_string_array();
  core_nodes_ = node_->get_parameter("core_nodes").as_string_array();
  base_frame_ = node_->get_parameter("base_frame").as_string();
  tcp_frame_ = node_->get_parameter("tcp_frame").as_string();
  network_ = QString::fromStdString(node_->get_parameter("arm_network").as_string());
  stop_ = QString::fromStdString(node_->get_parameter("stop_command").as_string());
  restart_ = QString::fromStdString(node_->get_parameter("restart_command").as_string());
  gazebo_ = QString::fromStdString(node_->get_parameter("gazebo_gui_command").as_string());
  pad_ = QString::fromStdString(node_->get_parameter("gamepad_command").as_string());
  docs_url_ = QString::fromStdString(node_->get_parameter("docs_url").as_string());
  log_folder_ = QString::fromStdString(node_->get_parameter("log_folder").as_string());
  version_ = QString::fromStdString(node_->get_parameter("version").as_string());
  repo_url_ = QString::fromStdString(node_->get_parameter("repo_url").as_string());
  if (repo_url_.isEmpty()) {
    repo_url_ = QStringLiteral("https://github.com/ignacio-martinez-f/robotic_arm");
  }
  steps_mm_ = node_->get_parameter("jog_steps_mm").as_double_array();
  steps_deg_ = node_->get_parameter("jog_steps_deg").as_double_array();

  const QString language_code =
    QString::fromStdString(node_->get_parameter("language").as_string());
  if (language_code == QLatin1String("en")) {
    initial_language_ = Language::EN;
    language_ = Language::EN;
  } else if (language_code != QLatin1String("es")) {
    RCLCPP_WARN(node_->get_logger(),
      "unknown language '%s'; using 'es'", qUtf8Printable(language_code));
  }

  sub_state_ = node_->create_subscription<StateMsg>(
    "/system_state", latched(),
    [this](StateMsg::ConstSharedPtr msg) {onState(msg);});

  // Where the arm is, already in BPos, MPos and WPos: mode_manager owns the
  // zeros and does the sums once for every interface.
  sub_position_ = node_->create_subscription<barc_interfaces::msg::ArmPosition>(
    "/arm_position", 10,
    [this](barc_interfaces::msg::ArmPosition::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(position_mutex_);
      last_position_ = *msg;
      last_position_time_ = now();
    });

  sub_event_ = node_->create_subscription<EventMsg>(
    "/ui/event_log", 50,
    [this](EventMsg::ConstSharedPtr msg) {onEvent(msg);});

  // Latched: whoever opens later still learns what was already raised.
  sub_alarms_ = node_->create_subscription<AlarmsMsg>(
    "/active_alarms", latched(),
    [this](AlarmsMsg::ConstSharedPtr msg) {emit alarmsChanged(msg);});

  // The firmware's own message (arm_interfaces/ArmFault): the joint is a
  // number, 1..6, and 0 when the fault is about none. Kept only while the
  // fault is not FAULT_NONE.
  sub_fault_ = node_->create_subscription<arm_interfaces::msg::ArmFault>(
    "/arm_fault", 10,
    [this](arm_interfaces::msg::ArmFault::ConstSharedPtr msg) {
      arm_fault_ = (msg->fault != arm_interfaces::msg::ArmFault::FAULT_NONE)
      ? msg : nullptr;
    });

  // The real arm's encoders, relayed by arm_control (RELIABLE, 5 Hz): kept
  // here and painted at the readout rate, like the joints.
  sub_encoders_ = node_->create_subscription<arm_interfaces::msg::EncoderState>(
    "/arm_encoders", rclcpp::QoS(10).reliable(),
    [this](arm_interfaces::msg::EncoderState::ConstSharedPtr msg) {
      encoders_ = msg;
      encoders_time_ = now();
    });

  // Whether the real arm may be armed, latched like arm_control publishes it.
  // NOT cleared with the session: arm_control publishes it once per change,
  // and one that arrived just before the new session would be lost for
  // good. The screen shows it only on USB and WiFi, connected.
  sub_readiness_ = node_->create_subscription<barc_interfaces::msg::ArmReadiness>(
    "/arm_readiness", latched(),
    [this](barc_interfaces::msg::ArmReadiness::ConstSharedPtr msg) {
      ReadinessReading r;
      r.received = true;
      r.firmware_known = msg->firmware_known;
      r.contract_ok = msg->contract_ok;
      r.firmware = QString::fromStdString(msg->firmware);
      r.contract_version = msg->contract_version;
      r.contract_expected = msg->contract_expected;
      for (const auto & c : msg->checks_failed) {
        r.checks.push_back(QString::fromStdString(c));
      }
      r.drives = msg->drives;
      r.ready = msg->ready;
      r.reason = QString::fromStdString(msg->reason);
      emit readinessChanged(r);
    });

  sub_heartbeat_ = node_->create_subscription<barc_interfaces::msg::Heartbeat>(
    "/node_heartbeat", 20,
    [this](barc_interfaces::msg::Heartbeat::ConstSharedPtr msg) {
      heartbeats_[QString::fromStdString(msg->node)] =
      NodeHeartbeat{now(), msg->status, QString::fromStdString(msg->detail)};
    });

  sub_joints_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10,
    [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {joints_ = msg;});

  // How the arm is reached. Latched like /system_state: whoever opens after
  // link_manager published still learns the port in use, and with another
  // QoS the subscription would receive nothing without a word. The title
  // comes from here too -- BARC Sim with the simulator, BARC with the rest --:
  // the open port decides it, not a launch parameter, because the port is
  // chosen at run time.
  sub_link_ = node_->create_subscription<barc_interfaces::msg::LinkState>(
    "/link_state", latched(),
    [this](barc_interfaces::msg::LinkState::ConstSharedPtr msg) {
      onPort(*msg);
    });

  // The routine library and the routine in progress. Both latched, so a window
  // opened after they were published still has them.
  sub_catalogue_ = node_->create_subscription<CatalogueMsg>(
    "/routine_catalogue", latched(),
    [this](CatalogueMsg::ConstSharedPtr msg) {emit catalogueChanged(msg);});
  sub_playback_ = node_->create_subscription<PlaybackMsg>(
    "/playback_state", latched(),
    [this](PlaybackMsg::ConstSharedPtr msg) {emit playbackChanged(msg);});
  // Its signals and variables, five times a second while it runs; latched,
  // so the last one (empty, once it ended) is there for a late window.
  sub_values_ = node_->create_subscription<ValuesMsg>(
    "/routine_values", latched(),
    [this](ValuesMsg::ConstSharedPtr msg) {emit routineValuesChanged(msg);});
  cli_load_ = node_->create_client<LoadRoutineSrv>(
    node_->get_parameter("load_routine_service").as_string());

  // The pad. What it does, latched like gamepad_driver publishes it; and its
  // controls as they are, read only to light them up on the map.
  sub_bindings_ = node_->create_subscription<barc_interfaces::msg::ControllerBindings>(
    "/controller_bindings", latched(),
    [this](barc_interfaces::msg::ControllerBindings::ConstSharedPtr msg) {
      PadState pad;
      pad.received = true;
      pad.profile = QString::fromStdString(msg->profile);
      pad.for_mode = msg->for_mode;
      pad.armed = msg->armed;
      pad.disarm_in = msg->disarm_in;
      pad.speed = msg->speed;
      pad.space = msg->space;
      pad.pad = QString::fromStdString(msg->pad);
      pad.layout = QString::fromStdString(msg->layout);
      for (const auto & b : msg->bindings) {
        pad.bindings.push_back(PadBinding{QString::fromStdString(b.control),
            QString::fromStdString(b.action), QString::fromStdString(b.label)});
      }
      emit padChanged(pad);
    });
  // The tool and its library, latched like tool_manager publishes them, so
  // the Tool tab is right as soon as it opens.
  sub_tool_ = node_->create_subscription<barc_interfaces::msg::ToolState>(
    "/tool_state", latched(),
    [this](barc_interfaces::msg::ToolState::ConstSharedPtr msg) {emit toolChanged(msg);});
  sub_tool_library_ = node_->create_subscription<barc_interfaces::msg::ToolLibrary>(
    "/tool_library", latched(),
    [this](barc_interfaces::msg::ToolLibrary::ConstSharedPtr msg) {
      emit toolLibraryChanged(msg);
    });
  // The teaching session. Latched: a window opened in the middle of one, or
  // after one was cut short, learns it at once. Each draft is also sent to
  // the kinematics (locateTeach) to find where its points are.
  sub_teach_ = node_->create_subscription<barc_interfaces::msg::TeachState>(
    "/teach_state", latched(),
    [this](barc_interfaces::msg::TeachState::ConstSharedPtr msg) {
      emit teachChanged(msg);
      locateTeach(msg);
    });
  joint_names_ = node_->get_parameter("joint_names").as_string_array();
  cli_fk_ = node_->create_client<moveit_msgs::srv::GetPositionFK>(
    node_->get_parameter("fk_service").as_string());
  // What the pad asks of this window: its own buttons, pressed from the
  // pad. Being subscribed is also how gamepad_driver knows there is an
  // interface to ask: with none it says so instead of sending.
  sub_pad_request_ = node_->create_subscription<std_msgs::msg::String>(
    "/gamepad_driver/ui_request", 10,
    [this](std_msgs::msg::String::ConstSharedPtr msg) {
      emit padRequest(QString::fromStdString(msg->data));
    });
  // BEST EFFORT, on purpose. The map only watches: a reliable reader that
  // fell behind could hold gamepad_driver back, which publishes this topic
  // from the callback that moves the arm. A best-effort one can only lose a
  // sample of its own, which here is a frame of a drawing.
  sub_joy_ = node_->create_subscription<sensor_msgs::msg::Joy>(
    node_->get_parameter("joy_topic").as_string(), rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::Joy::ConstSharedPtr msg) {
      const double t = now();
      if (pad_input_sent_ >= 0.0 && t - pad_input_sent_ < pad_input_period_) {
        return;
      }
      pad_input_sent_ = t;
      PadInput input;
      input.axes = QVector<float>(msg->axes.begin(), msg->axes.end());
      input.buttons = QVector<int>(msg->buttons.begin(), msg->buttons.end());
      emit padInput(input);
    });

  // NOT WIRED IN: nothing reads this buffer (see tf_ in bridge.hpp). It is
  // built with the node's clock.
  tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_, node_);

  cli_action_ = node_->create_client<barc_interfaces::srv::TriggerAction>(
    node_->get_parameter("action_service").as_string());
  cli_translate_ = node_->create_client<barc_interfaces::srv::Translate>(
    node_->get_parameter("translate_service").as_string());

  queue_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(50), [this]() {drainQueue(); drainLoads();});
  connection_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(500), [this]() {watchConnection();});

  const double hz = std::max(1.0, node_->get_parameter("readout_rate").as_double());
  readings_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(static_cast<int>(1000.0 / hz)),
    [this]() {emitReadings();});
  translations_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(200), [this]() {flushTranslations();});
  // Who is in the ROS graph, for the nodes that are starting: once a second
  // is enough for a list read by eye, and asking the graph is not free.
  graph_timer_ = node_->create_wall_timer(
    std::chrono::seconds(1), [this]() {
      std::set<QString> names;
      for (const auto & full : node_->get_node_names()) {
        const auto cut = full.rfind('/');
        names.insert(QString::fromStdString(
          cut == std::string::npos ? full : full.substr(cut + 1)));
      }
      graph_ = std::move(names);
    });
}

}  // namespace barc_gui
