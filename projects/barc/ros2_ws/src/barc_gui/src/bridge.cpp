#include "barc_gui/bridge.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include <QDesktopServices>
#include <QUrl>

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
  // 0.01 mm and this arm cannot give it: one microstep of J1 -- the one with
  // the lowest reduction and the longest lever -- moves the tip 0.45 mm
  // assuming 1/8 microstepping. The full estimate is in the barc_description
  // README.
  //
  // They are parameters because the 1/8 is an ASSUMPTION: the DM542
  // microstepping is not fixed yet, and the day it is the list changes
  // without touching code. The angular list starts at 0.25 because of J6,
  // which is direct drive and resolves 0.225 per microstep.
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
  // The real arm's own services, called directly and not through the door
  // (input_router has no action for them): one driver by hand (Status >
  // Advanced) and one encoder's zero (Status > Joints > Set zero). Relative,
  // like the rest.
  node_->declare_parameter<std::string>("set_driver_service", "mode_manager/set_driver");
  node_->declare_parameter<std::string>("zero_joint_service", "arm_control/zero_joint");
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

  // The firmware's own message (arm_interfaces, contract version 2): the
  // joint is a number, 1..6, and 0 when the fault is about none.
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
  // The teaching session. Latched: a window opened in the middle of one, or
  // after one was cut short, learns it at once.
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

  // With the node's wall clock, which never jumps: the one that jumps is the
  // port's, and the clearing on a session change takes care of that.
  tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_, node_);

  cli_action_ = node_->create_client<barc_interfaces::srv::TriggerAction>(
    node_->get_parameter("action_service").as_string());
  cli_translate_ = node_->create_client<barc_interfaces::srv::Translate>(
    node_->get_parameter("translate_service").as_string());
  cli_set_driver_ = node_->create_client<barc_interfaces::srv::SetDriver>(
    node_->get_parameter("set_driver_service").as_string());
  cli_zero_ = node_->create_client<barc_interfaces::srv::ZeroJoint>(
    node_->get_parameter("zero_joint_service").as_string());

  queue_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(50), [this]() {drainQueue(); drainDirect(); drainLoads();});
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

namespace
{
/// The key a taught point is cached under: its joint values, in microradians.
std::vector<long long> jointKey(const std::vector<double> & joints)
{
  std::vector<long long> key;
  key.reserve(joints.size());
  for (double q : joints) {
    key.push_back(std::llround(q * 1e6));
  }
  return key;
}
}  // namespace

void Bridge::locateTeach(barc_interfaces::msg::TeachState::ConstSharedPtr teach)
{
  using Step = barc_interfaces::msg::RoutineStep;
  using Waypoint = barc_interfaces::msg::Waypoint;
  located_ = teach;
  // The ticket tells the answers of this draft from those of one already
  // replaced: only the last one asked for is emitted when they are all in.
  const uint64_t ticket = ++locate_ticket_;
  auto pending = std::make_shared<int>(0);
  for (const auto & s : teach->steps) {
    if (s.kind != Step::KIND_MOVE || s.point.target_kind != Waypoint::TARGET_JOINTS ||
      s.point.joint_positions.size() != joint_names_.size())
    {
      continue;
    }
    const auto key = jointKey(s.point.joint_positions);
    if (fk_cache_.count(key) || !cli_fk_->service_is_ready()) {
      continue;
    }
    auto req = std::make_shared<moveit_msgs::srv::GetPositionFK::Request>();
    req->header.frame_id = base_frame_;
    req->fk_link_names = {tcp_frame_};
    req->robot_state.joint_state.name = joint_names_;
    req->robot_state.joint_state.position = s.point.joint_positions;
    ++*pending;
    cli_fk_->async_send_request(req,
      [this, key, ticket, pending](
        rclcpp::Client<moveit_msgs::srv::GetPositionFK>::SharedFuture future) {
        const auto res = future.get();
        // 1 is MoveItErrorCodes::SUCCESS.
        if (res && res->error_code.val == 1 && !res->pose_stamped.empty()) {
          const auto & p = res->pose_stamped.front().pose.position;
          fk_cache_[key] = {p.x, p.y, p.z};
        }
        if (--*pending == 0 && ticket == locate_ticket_) {
          emitTeachLocated();
        }
      });
  }
  // What is known already, at once: a draft whose points were all asked for
  // before needs no answer to be shown.
  emitTeachLocated();
}

void Bridge::emitTeachLocated()
{
  using Step = barc_interfaces::msg::RoutineStep;
  using Waypoint = barc_interfaces::msg::Waypoint;
  TeachPositions out;
  if (located_) {
    for (const auto & s : located_->steps) {
      StepPosition at;
      if (s.kind == Step::KIND_MOVE && s.point.target_kind == Waypoint::TARGET_JOINTS) {
        auto it = fk_cache_.find(jointKey(s.point.joint_positions));
        if (it != fk_cache_.end()) {
          at.known = true;
          at.x = it->second[0];
          at.y = it->second[1];
          at.z = it->second[2];
        }
      }
      out.push_back(at);
    }
  }
  emit teachLocated(out);
}

PortState Bridge::convertPort(const barc_interfaces::msg::LinkState & msg)
{
  // Copy, do not translate: the PortState enums carry LinkState's values, and
  // the texts come already written by link_manager.
  PortState e;
  e.port = msg.port;
  e.phase = msg.phase;
  e.attempt = msg.attempt;
  e.max_attempts = msg.max_attempts;
  e.detail = QString::fromStdString(msg.detail);
  e.active_option = QString::fromStdString(msg.active_option);
  for (int i = 0; i < PortState::kPorts; ++i) {
    const auto & p = msg.ports[i];
    e.available[i] = p.available;
    e.reason[i] = QString::fromStdString(p.unavailable_reason);
    e.default_label[i] = QString::fromStdString(p.default_label);
    e.help[i] = QString::fromStdString(p.help);
    for (const auto & o : p.options) {
      PortOption op;
      op.value = QString::fromStdString(o.value);
      op.text = QString::fromStdString(o.text);
      op.available = o.available;
      op.reason = QString::fromStdString(o.unavailable_reason);
      op.signal_dbm = o.signal_dbm;
      e.options[i].push_back(op);
    }
  }
  // Only the simulator has a folder: the one with the user's own worlds.
  e.folder = QString::fromStdString(
    msg.ports[PortState::index(PortState::SIM)].folder);
  return e;
}

void Bridge::onPort(const barc_interfaces::msg::LinkState & msg)
{
  const PortState port = convertPort(msg);
  {
    std::lock_guard<std::mutex> lock(port_mutex_);
    port_ = port;
  }
  // Compared for CHANGE, not for increase: a link_manager that restarts counts
  // from 0 again, and that is another session too. The first reading with 0
  // changes nothing, because there was none yet.
  const bool new_session = (msg.session != session_);
  const bool leaves_connected =
    (phase_ == PortState::CONNECTED && msg.phase != PortState::CONNECTED);
  if (new_session || leaves_connected) {
    clearReadings();
  }
  // A new port brings its own stack, and the nodes that only belonged to the
  // last one -- arm_control on USB and WiFi -- are forgotten with it: kept,
  // they would sit in the list as inactive for a port no longer open. The
  // nodes of the system itself stay, whatever the port.
  if (new_session) {
    for (auto it = heartbeats_.begin(); it != heartbeats_.end(); ) {
      const std::string name = it->first.toStdString();
      if (std::find(known_nodes_.begin(), known_nodes_.end(), name) == known_nodes_.end()) {
        it = heartbeats_.erase(it);
      } else {
        ++it;
      }
    }
  }
  session_ = msg.session;
  phase_ = msg.phase;
  // The session before the phase: both cross through the Qt queue, in order,
  // and the view has to reset its time before painting the model again.
  if (new_session) {
    emit sessionStarted();
  }
  emit portChanged(port);
}

void Bridge::clearReadings()
{
  // Static transforms survive clear(): tf2 keeps them in a StaticCache whose
  // clearList() does nothing, and that is welcome, because /tf_static is
  // latched and is not republished. What is cleared is the dynamic part,
  // which the new port fills again as soon as it publishes.
  tf_->clear();
  joints_.reset();
  arm_fault_.reset();
  encoders_.reset();
  encoders_time_ = -1.0;
}

PortState Bridge::port() const
{
  std::lock_guard<std::mutex> lock(port_mutex_);
  return port_;
}

void Bridge::openWorldsFolder()
{
  const QString folder = port().folder;
  if (folder.isEmpty()) {
    // Without /link_state yet it is not known where it is: no guessing.
    RCLCPP_WARN(node_->get_logger(),
      "worlds folder: link_manager has not published one");
    return;
  }
  if (!QDesktopServices::openUrl(QUrl::fromLocalFile(folder))) {
    RCLCPP_WARN(node_->get_logger(),
      "could not open %s in the file manager", qUtf8Printable(folder));
  }
}

double Bridge::secondsSinceState() const
{
  // Negative when none ever arrived. That is not the same as "long ago": the
  // bar says different things, and they are different.
  if (!ever_connected_) {
    return -1.0;
  }
  return now() - last_state_time_;
}

void Bridge::emitReadings()
{
  emit jointsChanged(jointReadings());
  emit tcpChanged(tcpReading());
  emit nodesChanged(nodeReadings());
  emit encodersChanged(encoderReadings());
}

JointReadings Bridge::jointReadings() const
{
  JointReadings out;
  // Outside CONNECTED, dashes: nobody is talking to the arm, and whatever
  // arrives while the port closes is not its current state.
  if (phase_ != PortState::CONNECTED) {
    return out;
  }
  auto msg = joints_;
  if (!msg || msg->name.empty()) {
    return out;
  }
  // Cut to the shorter one: if for whatever reason fewer positions than names
  // arrived, the ones present are shown instead of crashing.
  const size_t n = std::min(msg->name.size(), msg->position.size());
  auto fault = arm_fault_;
  for (size_t i = 0; i < n; ++i) {
    JointReading j;
    j.name = QString::fromStdString(msg->name[i]);
    j.degrees = msg->position[i] * 180.0 / M_PI;
    // Only if the arm spoke about THIS joint. Leaving it false does not say
    // "good", it says "nobody has said anything about it".
    // The fault names its joint by number (1..6); the names are this
    // window's `joint_names`, in that order.
    const size_t fault_joint = fault ? fault->joint : 0;
    if (fault && fault_joint >= 1 && fault_joint <= joint_names_.size() &&
      joint_names_[fault_joint - 1] == msg->name[i])
    {
      j.has_fault = true;
      j.fault = fault->fault;
    }
    out.push_back(j);
  }
  return out;
}

EncoderReadings Bridge::encoderReadings() const
{
  EncoderReadings out;
  // Like the joints: outside CONNECTED, or with nothing recent, dashes.
  if (phase_ != PortState::CONNECTED || !encoders_ || encoders_time_ < 0.0 ||
    now() - encoders_time_ > encoder_timeout_)
  {
    return out;
  }
  const size_t n = std::min(joint_names_.size(), encoders_->angle.size());
  for (size_t i = 0; i < n; ++i) {
    EncoderReading e;
    e.name = QString::fromStdString(joint_names_[i]);
    e.degrees = static_cast<double>(encoders_->angle[i]) * 180.0 / M_PI;
    e.valid = (encoders_->valid & (1u << i)) != 0;
    out.push_back(e);
  }
  return out;
}

NodeReadings Bridge::nodeReadings() const
{
  NodeReadings out;
  const double t_now = now();
  // The map comes sorted by name, which is how it has to be shown: a list
  // that reorders itself every time a heartbeat arrives cannot be read.
  for (const auto & entry_pair : heartbeats_) {
    NodeReading n;
    n.name = entry_pair.first;
    n.state = entry_pair.second.state;
    n.detail = entry_pair.second.detail;
    n.alive = (t_now - entry_pair.second.seen) <= heartbeat_timeout_;
    n.heard = true;
    out.push_back(n);
  }
  // And the known ones that never beat, as not alive.
  for (const auto & name : known_nodes_) {
    const QString q = QString::fromStdString(name);
    if (heartbeats_.find(q) == heartbeats_.end()) {
      NodeReading n;
      n.name = q;
      out.push_back(n);
    }
  }
  for (auto & n : out) {
    n.starting = !n.alive && graph_.count(n.name) > 0;
    n.core = std::find(core_nodes_.begin(), core_nodes_.end(),
        n.name.toStdString()) != core_nodes_.end();
  }
  return out;
}

namespace
{
/// A pose in mm and roll/pitch/yaw degrees.
PoseReading toReading(const geometry_msgs::msg::Pose & pose)
{
  const auto & p = pose.position;
  const auto & r = pose.orientation;

  // Quaternion to roll/pitch/yaw by hand, so as not to drag in another
  // library for six lines of trigonometry.
  const double sinr = 2.0 * (r.w * r.x + r.y * r.z);
  const double cosr = 1.0 - 2.0 * (r.x * r.x + r.y * r.y);
  const double sinp = 2.0 * (r.w * r.y - r.z * r.x);
  const double siny = 2.0 * (r.w * r.z + r.x * r.y);
  const double cosy = 1.0 - 2.0 * (r.y * r.y + r.z * r.z);
  const double degrees = 180.0 / M_PI;

  PoseReading out;
  out.x = p.x * 1000.0;
  out.y = p.y * 1000.0;
  out.z = p.z * 1000.0;
  out.rx = std::atan2(sinr, cosr) * degrees;
  // Clamped before asin: a quaternion with rounding noise can give something
  // like 1.0000001 and return NaN, which is painted as "nan" on screen.
  out.ry = std::asin(std::max(-1.0, std::min(1.0, sinp))) * degrees;
  out.rz = std::atan2(siny, cosy) * degrees;
  return out;
}
}  // namespace

TcpReading Bridge::tcpReading() const
{
  TcpReading out;
  // Same as the joints: without CONNECTED there is no tip to measure.
  if (phase_ != PortState::CONNECTED) {
    return out;
  }
  std::lock_guard<std::mutex> lock(position_mutex_);
  // Older than a second is a mode_manager that stopped talking: dashes, not
  // a position the arm has left.
  if (last_position_time_ < 0.0 || now() - last_position_time_ > 1.0 ||
    !last_position_.valid)
  {
    return out;
  }
  out.valid = true;
  out.reference = QString::fromStdString(last_position_.work_frame);
  out.bpos = toReading(last_position_.bpos);
  out.mpos = toReading(last_position_.mpos);
  out.wpos0 = toReading(last_position_.wpos0);
  out.wpos = toReading(last_position_.wpos);
  out.space = static_cast<int>(last_position_.active_work_space);
  out.wpos_valid = last_position_.wpos_valid;
  out.tool = QString::fromStdString(last_position_.tool);
  return out;
}

QString Bridge::text(const QString & original)
{
  if (original.isEmpty()) {
    return original;
  }
  std::lock_guard<std::mutex> lock(translation_mutex_);
  auto it = translations_.find({original, language_});
  if (it != translations_.end()) {
    return it->second;
  }
  to_translate_.insert(original);
  return original;
}

void Bridge::setLanguage(Language language)
{
  std::lock_guard<std::mutex> lock(translation_mutex_);
  language_ = language;
}

void Bridge::flushTranslations()
{
  std::vector<std::string> batch;
  Language language;
  {
    std::lock_guard<std::mutex> lock(translation_mutex_);
    if (translating_ || to_translate_.empty()) {
      return;
    }
    if (!cli_translate_->service_is_ready()) {
      // Without a translator there is nothing to wait for. The phrases are
      // dropped instead of piling up: if the node shows up later, the next
      // paint asks for them again by itself.
      to_translate_.clear();
      return;
    }
    language = language_;
    for (const auto & phrase : to_translate_) {
      batch.push_back(phrase.toStdString());
    }
    to_translate_.clear();
    translating_ = true;
  }

  auto req = std::make_shared<barc_interfaces::srv::Translate::Request>();
  req->texts = batch;
  req->language = (language == Language::EN) ? "en" : "es";

  cli_translate_->async_send_request(
    req,
    [this, batch, language](
      rclcpp::Client<barc_interfaces::srv::Translate>::SharedFuture future) {
      auto response = future.get();
      {
        std::lock_guard<std::mutex> lock(translation_mutex_);
        translating_ = false;
        // The translator returns as many phrases as it was given. If they do
        // not match, the whole batch is dropped: pairing a misaligned list by
        // position would put each translation on the phrase next to it.
        if (!response || response->texts.size() != batch.size()) {
          return;
        }
        for (size_t i = 0; i < batch.size(); ++i) {
          translations_[{QString::fromStdString(batch[i]), language}] =
          QString::fromStdString(response->texts[i]);
        }
      }
      emit translationsReady();
    });
}

double Bridge::now() const
{
  return static_cast<double>(node_->get_clock()->now().nanoseconds()) / 1e9;
}

void Bridge::onState(StateMsg::ConstSharedPtr msg)
{
  last_state_time_ = now();
  if (!connected_) {
    connected_ = true;
    ever_connected_ = true;
    emit connectionChanged(true);
    // A line of its own on connecting. /ui/event_log is not latched, so an
    // interface that opens after the system finds the panel blank and cannot
    // tell whether there is nothing or nothing arrives.
    localLine(0, "log_connected");
  }
  emit stateReceived(msg);
}

void Bridge::onEvent(EventMsg::ConstSharedPtr msg)
{
  emit eventReceived(msg);
}

void Bridge::watchConnection()
{
  // /system_state is republished with a heartbeat precisely so that its
  // absence can be noticed. Without this, the last message would stay on
  // screen forever and the operator would be reading a machine that is gone.
  if (!connected_) {
    return;
  }
  if (now() - last_state_time_ > state_timeout_) {
    connected_ = false;
    localLine(2, "log_no_state");
    emit connectionChanged(false);
  }
}

void Bridge::request(const QString & action, const QString & argument)
{
  std::lock_guard<std::mutex> lock(queue_mutex_);
  queue_.emplace_back(action, argument);
}

void Bridge::drainQueue()
{
  for (;;) {
    std::pair<QString, QString> pending_request;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (queue_.empty()) {
        return;
      }
      pending_request = queue_.front();
      queue_.pop_front();
    }

    if (!cli_action_->service_is_ready()) {
      localLine(2, "log_no_router");
      continue;
    }

    auto req = std::make_shared<barc_interfaces::srv::TriggerAction::Request>();
    req->action = pending_request.first.toStdString();
    req->argument = pending_request.second.toStdString();

    const QString action = pending_request.first;
    cli_action_->async_send_request(
      req,
      [this, action](
        rclcpp::Client<barc_interfaces::srv::TriggerAction>::SharedFuture future) {
        auto response = future.get();
        if (!response) {
          localLine(1, "log_no_response", action);
        } else if (!response->success) {
          // The reason is written by input_router, which is the one that
          // knows why it said no. Here it is only framed.
          localLine(1, "log_rejected", action,
            QString::fromStdString(response->message));
        }
      });
  }
}

void Bridge::setDriver(int joint, bool on)
{
  std::lock_guard<std::mutex> lock(queue_mutex_);
  direct_.push_back(DirectCall{DirectCall::SET_DRIVER, joint, on});
}

void Bridge::zeroJoint(int joint)
{
  std::lock_guard<std::mutex> lock(queue_mutex_);
  direct_.push_back(DirectCall{DirectCall::ZERO_JOINT, joint, false});
}

void Bridge::drainDirect()
{
  for (;;) {
    DirectCall call {DirectCall::SET_DRIVER, 0, false};
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (direct_.empty()) {
        return;
      }
      call = direct_.front();
      direct_.pop_front();
    }
    const int joint = call.joint;
    const QString what = QStringLiteral("%1 J%2").arg(
      call.kind == DirectCall::SET_DRIVER ? QStringLiteral("set_driver")
      : QStringLiteral("zero_joint")).arg(joint);

    if (call.kind == DirectCall::SET_DRIVER) {
      if (!cli_set_driver_->service_is_ready()) {
        localLine(2, "log_no_service", what,
          QString::fromStdString(cli_set_driver_->get_service_name()));
        continue;
      }
      auto req = std::make_shared<barc_interfaces::srv::SetDriver::Request>();
      req->joint = static_cast<uint8_t>(joint);
      req->on = call.on;
      cli_set_driver_->async_send_request(
        req,
        [this, what](rclcpp::Client<barc_interfaces::srv::SetDriver>::SharedFuture future) {
          auto response = future.get();
          if (!response) {
            localLine(1, "log_no_response", what);
          } else if (!response->success) {
            // mode_manager's reason, framed like a refusal at the door. A
            // success needs no line: mode_manager writes its own.
            localLine(1, "log_rejected", what, QString::fromStdString(response->message));
          }
        });
      continue;
    }

    if (!cli_zero_->service_is_ready()) {
      localLine(2, "log_no_service", what,
        QString::fromStdString(cli_zero_->get_service_name()));
      emit zeroAnswered(joint, false, false, QString());
      continue;
    }
    auto req = std::make_shared<barc_interfaces::srv::ZeroJoint::Request>();
    req->joint = static_cast<uint8_t>(joint);
    cli_zero_->async_send_request(
      req,
      [this, joint, what](rclcpp::Client<barc_interfaces::srv::ZeroJoint>::SharedFuture future) {
        auto response = future.get();
        if (!response) {
          localLine(1, "log_no_response", what);
          emit zeroAnswered(joint, false, false, QString());
          return;
        }
        // The answer is in /ui/event_log already, written by arm_control:
        // writing it here as well would show every zero twice.
        emit zeroAnswered(joint, true, response->success,
          QString::fromStdString(response->message));
      });
  }
}

void Bridge::loadRoutine(const QString & name)
{
  std::lock_guard<std::mutex> lock(load_mutex_);
  if (std::find(loads_.begin(), loads_.end(), name) == loads_.end()) {
    loads_.push_back(name);
  }
}

void Bridge::drainLoads()
{
  if (load_sent_ >= 0.0) {
    if (now() - load_sent_ <= load_timeout_) {
      return;
    }
    // Given up on. An answer that still arrives carries an old ticket and is
    // dropped: the tab has already been told there was none.
    emit routineLoaded(load_name_, nullptr);
    load_sent_ = -1.0;
  }

  QString name;
  {
    std::lock_guard<std::mutex> lock(load_mutex_);
    if (loads_.empty()) {
      return;
    }
    name = loads_.front();
    loads_.pop_front();
  }
  if (!cli_load_->service_is_ready()) {
    emit routineLoaded(name, nullptr);
    return;
  }

  auto req = std::make_shared<LoadRoutineSrv::Request>();
  req->routine_name = name.toStdString();
  load_name_ = name;
  load_sent_ = now();
  const uint64_t ticket = ++load_ticket_;
  cli_load_->async_send_request(
    req,
    [this, name, ticket](rclcpp::Client<LoadRoutineSrv>::SharedFuture future) {
      if (ticket != load_ticket_ || load_sent_ < 0.0) {
        return;
      }
      load_sent_ = -1.0;
      emit routineLoaded(name, future.get());
    });
}

void Bridge::localLine(int level, const std::string & key,
  const QString & a1, const QString & a2)
{
  // It travels as a key and not as text, so the panel can write it again in
  // the other language. Writing it here would freeze it in whatever language
  // was set when it happened.
  emit ownLine(level, QString::fromStdString(key), a1, a2);
}

}  // namespace barc_gui
