// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include "barc_gui/status_panels.hpp"

#include <algorithm>
#include <cmath>

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QCursor>
#include <QFont>
#include <QHBoxLayout>
#include <QProgressBar>
#include <QStandardItemModel>
#include <QStringList>
#include <QToolButton>
#include <QVBoxLayout>

#include "barc_gui/clickable.hpp"
#include "barc_gui/fonts.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/units.hpp"

namespace barc_gui
{

using StateMsg = barc_interfaces::msg::SystemState;
using AlarmMsg = barc_interfaces::msg::Alarm;

namespace
{

// The grey of what goes along, the red of what stops and the green of what
// works. They live here and not scattered through the code so that two panels
// saying the same thing do not say it in two colours.
const char kGrey[] = "color: #888;";
const char kGreySmall[] = "color: #888; font-size: 8pt;";
const char kRed[] = "color: #a4161a; font-weight: bold;";
const char kGreen[] = "color: #2d6a4f;";
// The amber of what is under way and has not arrived yet: neither works nor
// fails.
const char kAmber[] = "color: #a06000; font-weight: bold;";

/// The cause of an alarm and its text key.
QString alarmKey(uint8_t cause)
{
  switch (cause) {
    case StateMsg::ALARM_TILT: return QStringLiteral("al_tilt");
    case StateMsg::ALARM_JOINT_LIMIT: return QStringLiteral("al_limit");
    case StateMsg::ALARM_ENCODER_MISMATCH: return QStringLiteral("al_encoder");
    case StateMsg::ALARM_HOMING_FAILED: return QStringLiteral("al_homing");
    case StateMsg::ALARM_ROUTINE_INVALID: return QStringLiteral("al_routine");
    case StateMsg::ALARM_ENCODER_LOST: return QStringLiteral("al_enc_lost");
    case StateMsg::ALARM_ENCODER_BUS: return QStringLiteral("al_enc_bus");
    case StateMsg::ALARM_DRIVER_FAULT: return QStringLiteral("al_driver");
    case StateMsg::ALARM_ROUTINE_FAILED: return QStringLiteral("al_routine_failed");
    default: return QStringLiteral("al_other");
  }
}

// The severity and its colour. The numbers are NOT ordered by gravity -- HALT
// is zero so that an unfilled field stops the arm -- so they are never compared
// with < or >: they are looked up by name.
void severity(uint8_t sev, QString * key, QString * color)
{
  switch (sev) {
    case StateMsg::SEVERITY_NOTICE:
      *key = QStringLiteral("sev_notice"); *color = QStringLiteral("#d9a520"); return;
    case StateMsg::SEVERITY_BLOCK:
      *key = QStringLiteral("sev_blocking"); *color = QStringLiteral("#a4161a"); return;
    case StateMsg::SEVERITY_HALT:
      *key = QStringLiteral("sev_halt"); *color = QStringLiteral("#a4161a"); return;
    case StateMsg::SEVERITY_DEENERGISE:
      *key = QStringLiteral("sev_cut"); *color = QStringLiteral("#6a040f"); return;
    default:
      *key = QStringLiteral("sev_blocking"); *color = QStringLiteral("#a4161a"); return;
  }
}

/// What the arm says about the encoder of a joint.
/**
 * With no fault it shows "ok" in GREY, not in green: grey is "no news", and
 * green would claim a check that does not exist.
 */
void encoder(bool known, uint8_t fault, QString * key, QString * color)
{
  using FaultMsg = arm_interfaces::msg::ArmFault;
  if (known && fault == FaultMsg::FAULT_ENCODER_LOST) {
    *key = QStringLiteral("enc_lost"); *color = QStringLiteral("#a4161a");
  } else if (known && fault == FaultMsg::FAULT_ENCODER_BUS) {
    *key = QStringLiteral("enc_bus"); *color = QStringLiteral("#a4161a");
  } else if (known && fault == FaultMsg::FAULT_DRIVER) {
    *key = QStringLiteral("enc_driver"); *color = QStringLiteral("#a06000");
  } else {
    *key = QStringLiteral("enc_ok"); *color = QStringLiteral("#888888");
  }
}

void nodeStatus(uint8_t state, QString * key, QString * color)
{
  using NodeHeartbeat = barc_interfaces::msg::Heartbeat;
  switch (state) {
    case NodeHeartbeat::STATUS_BUSY:
      *key = QStringLiteral("node_busy"); *color = QStringLiteral("#1d4e89"); return;
    case NodeHeartbeat::STATUS_DEGRADED:
      *key = QStringLiteral("node_degraded"); *color = QStringLiteral("#a06000"); return;
    default:
      *key = QStringLiteral("node_ok"); *color = QStringLiteral("#2d6a4f"); return;
  }
}

/// The text with its HTML characters escaped, ready to go inside rich text.
/**
 * The detail of an alarm is written by whoever raised it, and it may carry a
 * `<` from a limit or an `&` from anywhere. Unescaped, Qt swallows it as
 * markup and the line disappears from the screen.
 */
QString escapeHtml(const QString & text)
{
  return text.toHtmlEscaped();
}

}  // namespace

// ------------------------------------------------------------ the decisions
bool stopReleasable(const StateMsg & s)
{
  return s.estop_latched && !s.estop_hw &&
         (s.mode != StateMsg::MODE_ALARM ||
          s.alarm_cause == StateMsg::ALARM_ENCODER_MISMATCH);
}

DrivesLook drivesLook(bool has_state, const StateMsg & s)
{
  DrivesLook look {"drives_disarmed", "#6c757d", false, DrivesLook::NONE, "drives_tip"};
  if (!has_state) {
    return look;
  }
  const bool connected = s.mode != StateMsg::MODE_NO_PORT &&
    s.mode != StateMsg::MODE_DISCONNECTED;
  if (!connected) {
    // grey, and nothing to press: there is no arm to arm
    return look;
  }
  if (s.estop_latched) {
    // Stopped. The stop can be released once the button is up and no alarm
    // blocks (stopReleasable); releasing it leaves the arm disarmed (the
    // owner, 2026-11-30).
    const bool releasable = stopReleasable(s);
    look.key = releasable ? "drives_release" : "drives_stopped";
    look.colour = releasable ? "#c2570c" : "#6a040f";
    look.can = releasable;
    look.action = DrivesLook::REARM;
    return look;
  }
  if (!s.drives_enabled) {
    // Disarmed. After a stop of an armed arm, or drivers set by hand, its
    // arming is called the rearm: the same order (mode_manager's enable),
    // the same check, every driver on, HOME first.
    const bool rearm = s.rearm_due || s.drivers_by_hand;
    look.key = rearm ? "drives_rearm" : "drives_disarmed";
    look.colour = rearm ? "#c2570c" : "#a4161a";
    look.can = s.mode == StateMsg::MODE_DISABLED;
    look.action = DrivesLook::ENABLE;
    if (s.drivers_by_hand) {
      look.tip = "drives_hand_tip";
    }
    return look;
  }
  // Armed: amber until the first HOME is done, green after.
  look.key = "drives_armed";
  look.colour = s.homed ? "#2d6a4f" : "#a06000";
  look.can = s.mode == StateMsg::MODE_IDLE;
  look.action = DrivesLook::DISABLE;
  return look;
}

bool realArm(const PortState & port)
{
  return port.port == PortState::USB || port.port == PortState::WIFI;
}

QString driversBlocked(bool has_state, const StateMsg & s, const PortState & port)
{
  if (!realArm(port) || port.phase != PortState::CONNECTED || !has_state) {
    return QStringLiteral("real_arm_only");
  }
  if (s.estop_latched) {
    return QStringLiteral("drv_block_stop");
  }
  if (s.motion_active) {
    return QStringLiteral("drv_block_moving");
  }
  return QString();
}

const char * allDriversToggle(const ReadinessReading & readiness, bool * on)
{
  if (readiness.received && (readiness.drives & 0b111111u) == 0b111111u) {
    *on = false;
    return "drv_all_off";
  }
  *on = true;
  return "drv_all_on";
}

QString zeroBlocked(
  bool has_state, const StateMsg & s, const PortState & port, bool encoder_valid, bool pending)
{
  if (!realArm(port) || port.phase != PortState::CONNECTED || !has_state) {
    return QStringLiteral("real_arm_only");
  }
  if (pending) {
    return QStringLiteral("zero_block_pending");
  }
  // At rest, armed or not (the owner, 2026-12-08): the arm holds the posture
  // it was jogged to while each zero is set.
  if (s.motion_active) {
    return QStringLiteral("drv_block_moving");
  }
  if (!encoder_valid) {
    return QStringLiteral("zero_block_invalid");
  }
  return QString();
}

const char * controlModeKey(bool closed_loop, bool closed_active)
{
  if (!closed_loop) {
    return "ctl_open";
  }
  return closed_active ? "ctl_closed" : "ctl_closed_open";
}

QString controlModeBlocked(
  bool has_state, const StateMsg & s, const PortState & port,
  const ReadinessReading & readiness, bool encoders_known, bool pending)
{
  if (!realArm(port) || port.phase != PortState::CONNECTED || !has_state) {
    return QStringLiteral("real_arm_only");
  }
  if (readiness.received && readiness.firmware_known && !readiness.contract_ok) {
    return QStringLiteral("ctl_block_contract");
  }
  if (!encoders_known) {
    return QStringLiteral("ctl_block_no_data");
  }
  if (pending) {
    return QStringLiteral("ctl_block_pending");
  }
  // Armed is BARC's state (energised is not armed): all six on by hand,
  // disarmed, may change it.
  if (s.drives_enabled) {
    return QStringLiteral("zero_block_armed");
  }
  if (s.motion_active) {
    return QStringLiteral("drv_block_moving");
  }
  return QString();
}

const char * controlModeToggle(int board_mask, unsigned * target)
{
  if (board_mask == 0b111111) {
    *target = 0;
    return "ctl_all_open_button";
  }
  *target = 0b111111u;
  return "ctl_all_closed_button";
}

QString controlModeArgument(unsigned closed_mask)
{
  closed_mask &= 0b111111u;
  if (closed_mask == 0) {
    return QStringLiteral("closed:none");
  }
  if (closed_mask == 0b111111u) {
    return QStringLiteral("closed:all");
  }
  QStringList joints;
  for (int j = 0; j < 6; ++j) {
    if (closed_mask & (1u << j)) {
      joints << QStringLiteral("j%1").arg(j + 1);
    }
  }
  return QStringLiteral("closed:") + joints.join(QLatin1Char(','));
}

QString checkKey(const QString & name)
{
  // Written out, not composed: the key-sweep test looks for every key as a
  // literal, and the names are arm_control's (readiness.py CHECKS).
  static const char * const kKeys[][2] = {
    {"can", "check_can"}, {"node", "check_node"}, {"encoders", "check_encoders"},
    {"drivers", "check_drivers"}, {"tilt", "check_tilt"}, {"config", "check_config"},
    {"stop", "check_stop"}};
  for (const auto & k : kKeys) {
    if (name == QLatin1String(k[0])) {
      return QString::fromLatin1(k[1]);
    }
  }
  return QString();
}

// ---------------------------------------------------------------- position
PositionPanel::PositionPanel()
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(2);

  // FOUR lines, all of them computed by mode_manager (/arm_position):
  //   MPos   the FLANGE (FCP) from the machine zero, which is the flange at
  //          home: 0 0 0 at home whatever tool is fitted.
  //   WPos0  the TCP from the TCP at home: 0 0 0 at home too.
  //   WPosN  the TCP from the active work zero, along its axes: what goals
  //          are written in and what the rest of the screen shows.
  //   BPos   the TCP from base_link: what TF, the logs and the routines use.
  // ALL ALIKE: the same font and colour for the four numbers and for the
  // four labels, so none reads as more important than another.
  // A selector between them would force remembering which one is set, and
  // the number reads just as well in every case -- which is exactly the
  // problem. Showing WPos also makes SET ZERO visible: it goes to zero in
  // front of whoever pressed it.
  auto row = [col](QLabel *& label, QLabel *& value, const QString & name) {
      auto * r = new QHBoxLayout();
      r->setSpacing(4);
      label = new QLabel(name);
      label->setStyleSheet(QStringLiteral("color: #888; font-size: 8pt;"));
      label->setMinimumWidth(40);
      value = new QLabel();
      value->setFont(mono(10));
      r->addWidget(label);
      r->addWidget(value, 1);
      col->addLayout(r);
    };
  // The names are set in retranslate(): two of them are words, not notation.
  // TOP DOWN: the active WPos, the one worked in; the TCP origin; then the
  // machine's and the base's, which are for checking.
  row(e_work_, work_, QStringLiteral("WPos"));
  row(e_work0_, work0_, QString());
  row(e_machine_, line_, QString());
  row(e_base_, base_, QString());

  // Under which frame and in which system the numbers above are read.
  // Informative: the motion menu chooses it, and here it is only stated.
  mode_ = new QLabel();
  mode_->setStyleSheet(QLatin1String(kGreySmall));
  col->addWidget(mode_);

  note_ = new QLabel();
  note_->setStyleSheet(QLatin1String(kGreySmall));
  col->addWidget(note_);

  retranslate();
}

void PositionPanel::setMode(bool relative, CoordSystem coord_system)
{
  relative_ = relative;
  coord_system_ = coord_system;
  present(last_reading_);
}

QString PositionPanel::compose(double x, double y, double z) const
{
  // In and out in mm and degrees.
  const double degrees = 180.0 / M_PI;
  if (coord_system_ == CoordSystem::Cylindrical) {
    return QStringLiteral("rho %1  phi %2  Z %3")
           .arg(std::hypot(x, y), 7, 'f', 1)
           .arg(std::atan2(y, x) * degrees, 7, 'f', 1)
           .arg(z, 7, 'f', 1);
  }
  if (coord_system_ == CoordSystem::Spherical) {
    return QStringLiteral("r %1  theta %2  phi %3")
           .arg(std::sqrt(x * x + y * y + z * z), 7, 'f', 1)
           .arg(std::atan2(std::hypot(x, y), z) * degrees, 7, 'f', 1)
           .arg(std::atan2(y, x) * degrees, 7, 'f', 1);
  }
  return QStringLiteral("X %1  Y %2  Z %3")
         .arg(x, 7, 'f', 1).arg(y, 7, 'f', 1).arg(z, 7, 'f', 1);
}

QString PositionPanel::present(const TcpReading & tcp)
{
  last_reading_ = tcp;

  // The mode label is ALWAYS painted, with or without a reading: it says under
  // which convention the numbers will be read when they arrive, and that does
  // not depend on their having arrived.
  const QString which = relative_ ? T("coord_relative") : T("coord_absolute");
  QString sys_text;
  switch (coord_system_) {
    case CoordSystem::Cylindrical: sys_text = T("sys_cylindrical"); break;
    case CoordSystem::Spherical: sys_text = T("sys_spherical"); break;
    default: sys_text = T("sys_cartesian"); break;
  }
  mode_->setText(QStringLiteral("%1 · %2").arg(which, sys_text));

  if (!tcp.valid) {
    line_->setText(T("no_data"));
    work0_->setText(T("no_data"));
    work_->setText(T("no_data"));
    base_->setText(T("no_data"));
    note_->setText(T("no_transform"));
    return T("no_data");
  }

  // MPos is the FLANGE from the MACHINE ZERO (the flange at home): at home it
  // reads three zeros with any tool, which is what an operator expects of the
  // machine position.
  line_->setText(compose(tcp.mpos.x, tcp.mpos.y, tcp.mpos.z));
  work0_->setText(compose(tcp.wpos0.x, tcp.wpos0.y, tcp.wpos0.z));
  base_->setText(compose(tcp.bpos.x, tcp.bpos.y, tcp.bpos.z));
  note_->setText(T("pos_note")
    .arg(tcp.tool.isEmpty() ? T("pos_no_tool") : tcp.tool,
    tcp.space == 0 ? T("space_absolute") :
    tcp.space == 4 ? T("coord_machine") :
    tcp.space == 5 ? T("coord_base") : T("space_relative").arg(tcp.space)));

  if (tcp.wpos_valid) {
    const QString work = compose(tcp.wpos.x, tcp.wpos.y, tcp.wpos.z);
    work_->setText(work);
    return work;
  }
  // With no zero set, three zeros are not shown: it says there is no zero.
  // Three zeros are a position, and a false position is worse than a gap.
  work_->setText(T("no_zero_set"));
  return T("no_zero_set");
}

void PositionPanel::retranslate()
{
  setTitle(T("group_position"));
  e_machine_->setText(T("coord_machine"));
  e_work0_->setText(T("coord_origin_tcp"));
  e_base_->setText(T("coord_base"));
  // ONE WIDTH FOR THE FOUR NAMES, the widest one's in this language, so the
  // four rows of numbers start in the same column and read as a table.
  int widest = 0;
  for (auto * l : {e_machine_, e_work0_, e_work_, e_base_}) {
    widest = std::max(widest, l->fontMetrics().horizontalAdvance(l->text()));
  }
  for (auto * l : {e_machine_, e_work0_, e_work_, e_base_}) {
    l->setFixedWidth(widest + 6);
  }
  // What each line measures, on hover: the label stays short.
  e_work0_->setToolTip(T("wpos0_help"));
  work0_->setToolTip(T("wpos0_help"));
  e_machine_->setToolTip(T("mpos_help"));
  line_->setToolTip(T("mpos_help"));
  e_work_->setToolTip(T("wpos_help"));
  work_->setToolTip(T("wpos_help"));
  e_base_->setToolTip(T("bpos_help"));
  base_->setToolTip(T("bpos_help"));
  present(last_reading_);
}

// ------------------------------------------------------------------ joints
JointsPanel::JointsPanel()
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(2);

  grid_ = new QGridLayout();
  grid_->setHorizontalSpacing(6);
  grid_->setVerticalSpacing(1);
  col->addLayout(grid_);

  note_ = new QLabel();
  note_->setStyleSheet(QLatin1String(kGreySmall));
  note_->setWordWrap(true);
  col->addWidget(note_);

  // A zero whose answer never comes (arm_control gone) does not leave the
  // buttons dim for good: arm_control answers within about 3 s.
  pending_timer_ = new QTimer(this);
  pending_timer_->setSingleShot(true);
  connect(pending_timer_, &QTimer::timeout, this, [this]() {zeroAnswered(pending_);});

  retranslate();
}

JointsPanel::Row & JointsPanel::row(const QString & name)
{
  for (size_t i = 0; i < order_.size(); ++i) {
    if (order_[i] == name) {
      return rows_[i];
    }
  }
  // Rows are created as joints arrive: /joint_states sets the names, not this.
  const int i = static_cast<int>(order_.size());
  QString short_name = name;
  short_name.replace(QLatin1String("joint_"), QLatin1String("J"));

  auto * label = new QLabel(short_name);
  label->setStyleSheet(QStringLiteral("color: #666;"));
  label->setFont(mono());
  auto * value = new QLabel();
  value->setFont(mono(10));
  value->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  auto * degrees = new QLabel(units().name());
  degrees->setStyleSheet(QStringLiteral("color: #666;"));
  degrees->setFont(mono());
  auto * state = new QLabel();
  state->setFont(mono(8));
  // The real arm's encoder, its control mode and its zero: three more
  // columns, hidden off the real arm (drawEncoders).
  auto * enc = new QLabel();
  enc->setFont(mono(8));
  enc->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  auto * mode = new QLabel();
  mode->setFont(mono(8));
  auto * zero = new QToolButton();
  zero->setAutoRaise(false);
  const int index = i;
  connect(zero, &QToolButton::clicked, this, [this, index]() {
      const Row & r = rows_[static_cast<size_t>(index)];
      if (r.number > 0) {
        emit zeroRequested(r.number);
      }
    });

  grid_->addWidget(label, i, 0);
  grid_->addWidget(value, i, 1);
  grid_->addWidget(degrees, i, 2);
  grid_->addWidget(state, i, 3);
  grid_->addWidget(enc, i, 4);
  grid_->addWidget(mode, i, 5);
  grid_->addWidget(zero, i, 6);
  grid_->setColumnStretch(1, 1);
  grid_->setColumnStretch(3, 1);

  order_.push_back(name);
  rows_.push_back(Row{value, state, degrees, enc, mode, zero, 0, false});
  retranslateRow(rows_.back());
  return rows_.back();
}

void JointsPanel::retranslateRow(Row & r)
{
  r.encoder->setToolTip(T("enc_help"));
  r.zero->setText(T("zero_button"));
}

void JointsPanel::refreshEncoders(const EncoderReadings & encoders)
{
  encoders_ = encoders;
  drawEncoders();
}

void JointsPanel::refreshState(const StateMsg & state)
{
  state_ = state;
  has_state_ = true;
  drawEncoders();
}

void JointsPanel::refreshPort(const PortState & port)
{
  port_ = port;
  drawEncoders();
}

void JointsPanel::markDisconnected()
{
  has_state_ = false;
  drawEncoders();
}

void JointsPanel::zeroAnswered(int joint)
{
  if (pending_ == 0 || (joint != 0 && joint != pending_)) {
    return;
  }
  pending_ = 0;
  pending_timer_->stop();
  drawEncoders();
}

void JointsPanel::drawEncoders()
{
  // Off the real arm there are no encoders to show: the three columns go.
  const bool real = realArm(port_);
  for (int i = 0; i < encoders_.size(); ++i) {
    Row & r = row(encoders_[i].name);
    r.number = i + 1;
  }
  for (size_t i = 0; i < rows_.size(); ++i) {
    Row & r = rows_[i];
    r.encoder->setVisible(real);
    r.mode->setVisible(real);
    r.zero->setVisible(real);
    if (!real) {
      continue;
    }
    // The reading of THIS joint's encoder, by name; none is dashes.
    const EncoderReading * e = nullptr;
    for (const auto & candidate : encoders_) {
      if (candidate.name == order_[i]) {
        e = &candidate;
      }
    }
    r.valid = e != nullptr && e->valid;
    if (r.valid) {
      r.encoder->setText(T("enc_value")
        .arg(units().present(e->degrees), 7, 'f', units().decimals()));
      r.encoder->setStyleSheet(QStringLiteral("color: #333;"));
    } else {
      r.encoder->setText(T("enc_value").arg(T("no_data"), 7));
      r.encoder->setStyleSheet(QLatin1String(kGrey));
    }
    // Its control mode as the board reports it (contract 3), whether or not
    // the encoder reads: configured closed and running open is the case to
    // see, and it says so in amber.
    if (e != nullptr) {
      const char * key = controlModeKey(e->closed_loop, e->closed_active);
      r.mode->setText(T(key));
      const bool degraded = e->closed_loop && !e->closed_active;
      r.mode->setStyleSheet(QLatin1String(degraded ? kAmber
        : e->closed_loop ? kGreen : kGrey));
      r.mode->setToolTip(degraded ? T("ctl_closed_open_help") + QStringLiteral("\n\n") +
        T("ctl_help") : T("ctl_help"));
    } else {
      r.mode->setText(QString());
      r.mode->setToolTip(T("ctl_help"));
    }
    const QString why = zeroBlocked(has_state_, state_, port_, r.valid && r.number > 0,
        pending_ != 0);
    r.zero->setEnabled(why.isEmpty());
    r.zero->setToolTip(why.isEmpty() ? T("enc_zero_help")
      : T("enc_zero_help") + QStringLiteral("\n\n") + T(why));
  }
}

void JointsPanel::startZero(int joint)
{
  pending_ = joint;
  pending_timer_->start(6000);
  drawEncoders();
}

void JointsPanel::refresh(const JointReadings & joints)
{
  last_joints_read_ = joints;
  if (joints.isEmpty()) {
    note_->setText(T("no_joints"));
    for (auto & f : rows_) {
      f.value->setText(T("no_data"));
      f.state->setText(QString());
    }
    return;
  }
  note_->setText(T("joints_note"));
  for (const auto & j : joints) {
    Row & f = row(j.name);
    f.value->setText(QStringLiteral("%1")
      .arg(units().present(j.degrees), 7, 'f', units().decimals()));
    f.unit->setText(units().name());
    QString key, color;
    encoder(j.has_fault, j.fault, &key, &color);
    f.state->setText(T(key));
    f.state->setStyleSheet(QStringLiteral("color: %1;").arg(color));
  }
}

void JointsPanel::retranslate()
{
  setTitle(T("group_joints"));
  for (auto & r : rows_) {
    retranslateRow(r);
  }
  refresh(last_joints_read_);
  drawEncoders();
}

// ----------------------------------------------------------------- drivers
DriversPanel::DriversPanel()
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(3);

  note_ = new QLabel();
  note_->setWordWrap(true);
  note_->setStyleSheet(QLatin1String(kGreySmall));
  col->addWidget(note_);

  auto * row = new QHBoxLayout();
  row->setSpacing(8);
  for (int j = 0; j < 6; ++j) {
    auto * box = new QCheckBox(QStringLiteral("J%1").arg(j + 1));
    // A click is a REQUEST: the box goes back to what the firmware says at
    // once, and changes only when /arm_readiness does.
    connect(box, &QCheckBox::clicked, this, [this, j](bool checked) {
        draw();
        emit driverRequested(j + 1, checked);
      });
    boxes_[j] = box;
    row->addWidget(box);
  }
  row->addStretch(1);
  all_ = new QPushButton();
  connect(all_, &QPushButton::clicked, this, [this]() {
      bool on = true;
      allDriversToggle(readiness_, &on);
      emit allDriversRequested(on);
    });
  row->addWidget(all_);
  col->addLayout(row);

  why_ = new QLabel();
  why_->setWordWrap(true);
  col->addWidget(why_);

  retranslate();
}

void DriversPanel::refreshState(const StateMsg & state)
{
  state_ = state;
  has_state_ = true;
  draw();
}

void DriversPanel::refreshPort(const PortState & port)
{
  port_ = port;
  draw();
}

void DriversPanel::refreshReadiness(const ReadinessReading & readiness)
{
  readiness_ = readiness;
  draw();
}

void DriversPanel::markDisconnected()
{
  has_state_ = false;
  draw();
}

void DriversPanel::draw()
{
  const QString blocked = driversBlocked(has_state_, state_, port_);
  // Energised as the FIRMWARE reports it, armed or not: after a stop J2 and
  // J3 keep holding the disarmed arm, and the box says so.
  const bool known = has_state_ && realArm(port_) && readiness_.received;
  for (int j = 0; j < 6; ++j) {
    const bool on = known && (readiness_.drives & (1u << j));
    const bool before = boxes_[j]->blockSignals(true);
    boxes_[j]->setChecked(on);
    boxes_[j]->blockSignals(before);
    boxes_[j]->setEnabled(blocked.isEmpty());
    boxes_[j]->setToolTip(blocked.isEmpty() ? T("drv_box_help") : T(blocked));
  }
  // One button for all six, its label following the firmware's drivers.
  bool all_on = true;
  all_->setText(T(allDriversToggle(readiness_, &all_on)));
  all_->setEnabled(blocked.isEmpty());
  all_->setToolTip(blocked.isEmpty() ? T("drv_all_help")
    : T("drv_all_help") + QStringLiteral("\n\n") + T(blocked));
  // What matters most first: a driver changed by hand stops everything.
  if (has_state_ && state_.drivers_by_hand && realArm(port_)) {
    why_->setText(T("drv_by_hand"));
    why_->setStyleSheet(QLatin1String(kAmber));
    why_->setVisible(true);
  } else if (!blocked.isEmpty()) {
    why_->setText(T(blocked));
    why_->setStyleSheet(QLatin1String(kGreySmall));
    why_->setVisible(true);
  } else {
    why_->setVisible(false);
  }
}

void DriversPanel::retranslate()
{
  setTitle(T("group_drivers"));
  note_->setText(T("drv_note"));
  draw();
}

// ------------------------------------------------------------ control mode
ControlModePanel::ControlModePanel()
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(3);

  note_ = new QLabel();
  note_->setWordWrap(true);
  note_->setStyleSheet(QLatin1String(kGreySmall));
  col->addWidget(note_);

  auto * row = new QHBoxLayout();
  row->setSpacing(8);
  for (int j = 0; j < 6; ++j) {
    auto * box = new QCheckBox(QStringLiteral("J%1").arg(j + 1));
    // A click is the operator's choice, not an order: nothing goes out
    // until Apply.
    connect(box, &QCheckBox::clicked, this, [this]() {
        edited_ = static_cast<int>(boxesMask());
        draw();
      });
    boxes_[j] = box;
    row->addWidget(box);
  }
  row->addStretch(1);
  apply_ = new QPushButton();
  connect(apply_, &QPushButton::clicked, this, [this]() {
      if (edited_ >= 0) {
        emit modeRequested(static_cast<unsigned>(edited_));
      }
    });
  row->addWidget(apply_);
  col->addLayout(row);

  // One button that turns everything over, its label following the board.
  all_ = new QPushButton();
  connect(all_, &QPushButton::clicked, this, [this]() {
      unsigned target = 0;
      controlModeToggle(boardMask(), &target);
      emit modeRequested(target);
    });
  auto * all_row = new QHBoxLayout();
  all_row->addWidget(all_);
  all_row->addStretch(1);
  col->addLayout(all_row);

  board_ = new QLabel();
  board_->setWordWrap(true);
  col->addWidget(board_);

  why_ = new QLabel();
  why_->setWordWrap(true);
  col->addWidget(why_);

  // An answer that never comes (arm_control gone, a firmware that ignored
  // it) does not leave the box dim for good: arm_control answers within
  // about 3 s.
  pending_timer_ = new QTimer(this);
  pending_timer_->setSingleShot(true);
  connect(pending_timer_, &QTimer::timeout, this, [this]() {
      pending_ = -1;
      edited_ = -1;
      draw();
    });

  retranslate();
}

unsigned ControlModePanel::boxesMask() const
{
  unsigned mask = 0;
  for (int j = 0; j < 6; ++j) {
    if (boxes_[j]->isChecked()) {
      mask |= 1u << j;
    }
  }
  return mask;
}

int ControlModePanel::boardMask() const
{
  if (encoders_.isEmpty()) {
    return -1;
  }
  int mask = 0;
  for (int j = 0; j < encoders_.size() && j < 6; ++j) {
    if (encoders_[j].closed_loop) {
      mask |= 1 << j;
    }
  }
  return mask;
}

void ControlModePanel::refreshEncoders(const EncoderReadings & encoders)
{
  encoders_ = encoders;
  // The board reports what was sent: the wait is over, and the boxes
  // follow the board again.
  if (pending_ >= 0 && boardMask() == pending_) {
    pending_ = -1;
    edited_ = -1;
    pending_timer_->stop();
  }
  draw();
}

void ControlModePanel::refreshState(const StateMsg & state)
{
  state_ = state;
  has_state_ = true;
  draw();
}

void ControlModePanel::refreshPort(const PortState & port)
{
  port_ = port;
  draw();
}

void ControlModePanel::refreshReadiness(const ReadinessReading & readiness)
{
  readiness_ = readiness;
  draw();
}

void ControlModePanel::markDisconnected()
{
  has_state_ = false;
  draw();
}

void ControlModePanel::startApply(unsigned closed_mask)
{
  pending_ = static_cast<int>(closed_mask & 0b111111u);
  pending_timer_->start(6000);
  draw();
}

void ControlModePanel::applyAnswered(bool answered, bool success)
{
  if (pending_ < 0 || (answered && success)) {
    // Sent: the board's answer comes in /arm_encoders.
    return;
  }
  // Refused at the door, or no door: nothing was sent. The choice stays in
  // the boxes, to apply again.
  pending_ = -1;
  pending_timer_->stop();
  draw();
}

void ControlModePanel::draw()
{
  const int board = boardMask();
  const QString blocked = controlModeBlocked(has_state_, state_, port_, readiness_,
      board >= 0, pending_ >= 0);
  // While it cannot be used the boxes show the board, not a choice that
  // could not be applied anyway.
  if (!blocked.isEmpty() && pending_ < 0) {
    edited_ = -1;
  }
  const int shown = pending_ >= 0 ? pending_ : edited_ >= 0 ? edited_ : board;
  for (int j = 0; j < 6; ++j) {
    const bool before = boxes_[j]->blockSignals(true);
    boxes_[j]->setChecked(shown >= 0 && (shown & (1 << j)));
    boxes_[j]->blockSignals(before);
    boxes_[j]->setEnabled(blocked.isEmpty());
    boxes_[j]->setToolTip(blocked.isEmpty() ? T("ctl_box_help") : T(blocked));
  }
  apply_->setEnabled(blocked.isEmpty() && edited_ >= 0 && edited_ != board);
  apply_->setToolTip(blocked.isEmpty() ? T("ctl_apply_help") : T(blocked));
  unsigned target = 0;
  all_->setText(T(controlModeToggle(board, &target)));
  all_->setEnabled(blocked.isEmpty());
  all_->setToolTip(blocked.isEmpty() ? T("ctl_all_help")
    : T("ctl_all_help") + QStringLiteral("\n\n") + T(blocked));

  // What the board has, and the joints running open loop though set closed.
  if (board < 0 || !realArm(port_)) {
    board_->setText(T("ctl_board").arg(T("ctl_board_unknown")));
    board_->setStyleSheet(QLatin1String(kGreySmall));
  } else {
    QString words;
    if (board == 0) {
      words = T("ctl_all_open");
    } else if (board == 0b111111) {
      words = T("ctl_all_closed");
    } else {
      QStringList closed, open;
      for (int j = 0; j < 6; ++j) {
        ((board & (1 << j)) ? closed : open) << QStringLiteral("J%1").arg(j + 1);
      }
      words = T("ctl_lists").arg(closed.join(QStringLiteral(", ")),
          open.join(QStringLiteral(", ")));
    }
    QStringList degraded;
    for (int j = 0; j < encoders_.size() && j < 6; ++j) {
      if (encoders_[j].closed_loop && !encoders_[j].closed_active) {
        degraded << QStringLiteral("J%1").arg(j + 1);
      }
    }
    QString text = T("ctl_board").arg(words);
    if (!degraded.isEmpty()) {
      text += QStringLiteral("\n") + T("ctl_running_open").arg(
        degraded.join(QStringLiteral(", ")));
    }
    board_->setText(text);
    board_->setStyleSheet(degraded.isEmpty() ? QString() : QLatin1String(kAmber));
  }

  if (!blocked.isEmpty()) {
    why_->setText(T(blocked));
    why_->setStyleSheet(QLatin1String(kGreySmall));
    why_->setVisible(true);
  } else {
    why_->setVisible(false);
  }
}

void ControlModePanel::retranslate()
{
  setTitle(T("group_control_mode"));
  note_->setText(T("ctl_note"));
  apply_->setText(T("ctl_apply"));
  draw();
}

// ------------------------------------------------------------------- nodes
NodesPanel::NodesPanel(std::function<QString(const QString &)> foreign)
: foreign_(std::move(foreign))
{
  lines_ = new QLabel();
  lines_->setFont(mono(8));
  lines_->setTextFormat(Qt::RichText);
  auto * col = new QVBoxLayout(this);
  col->setSpacing(2);
  col->addWidget(lines_);
  retranslate();
}

void NodesPanel::refresh(const NodeReadings & nodes)
{
  latest_ = nodes;
  draw();
}

void NodesPanel::draw()
{
  if (latest_.isEmpty()) {
    lines_->setText(T("no_data"));
    return;
  }
  // FOUR GROUPS, each by name: the nodes running; the ones starting, already
  // in the ROS graph with no heartbeat yet, in yellow; the core nodes that
  // were running and went quiet, DOWN in red, since the system cannot work
  // without them; and the rest, inactive, in grey. A node that comes up --
  // the pad, switched on from Extras -- goes from grey to yellow to the
  // first group, and back down when it stops: the list says at a glance
  // what is running now and what is on its way.
  auto rank = [](const NodeReading & n) {
      if (n.alive) {
        return 0;
      }
      if (n.starting) {
        return 1;
      }
      return (n.core && n.heard) ? 2 : 3;
    };
  NodeReadings order = latest_;
  std::stable_sort(order.begin(), order.end(),
    [&rank](const NodeReading & a, const NodeReading & b) {
      if (rank(a) != rank(b)) {
        return rank(a) < rank(b);
      }
      return a.name < b.name;
    });
  QStringList out;
  for (const auto & n : order) {
    QString key, color;
    QString name = escapeHtml(n.name);
    switch (rank(n)) {
      case 0:
        nodeStatus(n.state, &key, &color);
        break;
      case 1:
        key = QStringLiteral("node_starting");
        color = QStringLiteral("#b8860b");
        break;
      case 2:
        key = QStringLiteral("node_down");
        color = QStringLiteral("#a4161a");
        break;
      default:
        key = QStringLiteral("node_absent");
        color = QStringLiteral("#999999");
        name = QStringLiteral("<span style='color:#999999'>%1</span>").arg(name);
        break;
    }
    QString line = QStringLiteral("%1 <span style='color:%2'>%3</span>")
      .arg(name, color, T(key));
    if (n.alive && !n.detail.isEmpty()) {
      line += QStringLiteral(" <span style='color:#888'>%1</span>")
        .arg(escapeHtml(foreign_(n.detail)));
    }
    out << line;
  }
  lines_->setText(out.join(QStringLiteral("<br>")));
}

void NodesPanel::retranslate()
{
  setTitle(T("group_nodes"));
  draw();
}

// -------------------------------------------------------------------- link
namespace
{

/// What is specific to each port on the screen, and nowhere else.
/**
 * The application is three operating modes in one program, one per port:
 * simulator, USB and WiFi. What changes from one to another -- its name, how
 * the gate names it, the label of the second row, what the rescan button looks
 * for, what to do if the link drops, whether it carries the folder button --
 * is in this table. The rest of the panel does not ask which port it is: it
 * looks here. Arranging the screen by port, should it ever be needed, starts
 * from this table and not from an `if` in every place.
 */
struct PortSide
{
  uint8_t port;
  const char * word;   // how the gate names it: connect/rescan <word>
  const char * name;    // key: the entry in the first row
  const char * option;    // key: the label of the second row
  const char * rescan;    // key: what the rescan button looks for
  const char * how;      // key: what to do when the link drops
  bool folder;           // whether it carries the Folder... button
};

const PortSide kPortSides[] = {
  {PortState::SIM, "sim", "port_sim", "option_world", "rescan_worlds",
    "link_how_sim", true},
  {PortState::USB, "usb", "port_usb", "option_port", "rescan_ports",
    "link_how_usb", false},
  {PortState::WIFI, "wifi", "port_wifi", "option_network", "rescan_network",
    "link_how_wifi", false},
};

/// How long an Open/Close waits for an answer before the button lights up
/// again. A rejection from the gate does not change the phase, and the button
/// cannot stay dim forever because of it.
constexpr int kRequestWaitMs = 3000;

/// The table row for that port, or null if it is none.
const PortSide * portSide(int port)
{
  for (const auto & l : kPortSides) {
    if (l.port == port) {
      return &l;
    }
  }
  return nullptr;
}

/// A device's signal as four bars and the number, to read it at a glance: four
/// bars and -47 dBm is very good, one bar and -85 dBm is poor. Zero is
/// "unknown" and nothing is painted. Four bars from -55 dBm, three from -65,
/// two from -75, one below.
QString signalText(int dbm)
{
  if (dbm == 0) {
    return QString();
  }
  const int bars = dbm >= -55 ? 4 : dbm >= -65 ? 3 : dbm >= -75 ? 2 : 1;
  static const QChar kBarStyle[] = {QChar(0x2582), QChar(0x2584), QChar(0x2586), QChar(0x2588)};
  QString s;
  for (int i = 0; i < 4; ++i) {
    s += i < bars ? kBarStyle[i] : QChar(0x2581);
  }
  return s + QStringLiteral(" %1 dBm").arg(dbm);
}

}  // namespace

QString portWord(int port)
{
  const PortSide * l = portSide(port);
  return l != nullptr ? QString::fromLatin1(l->word) : QString();
}

LinkPanel::LinkPanel(
  const QString & network, std::function<QString(const QString &)> foreign)
: foreign_(std::move(foreign)), network_(network)
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(3);

  // First row, the bCNC one: Connect via: [port] [Open]. The drop-down narrows
  // what can be chosen to what exists; what is not available shows in grey and
  // says why on hover.
  auto * row = new QHBoxLayout();
  row->setSpacing(4);
  e_port_ = new QLabel();
  row->addWidget(e_port_);
  port_ = new NoWheelCombo();
  port_->setFocusPolicy(Qt::StrongFocus);
  // The first entry is the "-- choose --" row, with nothing chosen. Open is
  // not enabled until the operator picks a real port.
  port_->addItem(QString(), static_cast<int>(PortState::NONE));
  for (const auto & l : kPortSides) {
    port_->addItem(QString(), static_cast<int>(l.port));
  }
  row->addWidget(port_, 1);
  open_ = new QPushButton();
  open_->setMinimumWidth(72);
  // One request at a time. The button goes dim on press and does not come
  // back until /link_state changes phase -- the real answer -- or, if it does
  // not change because the gate rejected it, until 3 s have passed. Without
  // this a double click would send two requests, and the second would come
  // back as a red rejection ("already closing") right after an Open or Close
  // that was going fine.
  pending_ = new QTimer(this);
  pending_->setSingleShot(true);
  connect(pending_, &QTimer::timeout, this, [this]() {drawPort();});
  connect(open_, &QPushButton::clicked, this, [this]() {
      if (pending_->isActive()) {
        return;
      }
      if (port_state_.phase == PortState::NO_PORT) {
        emit openRequested(port_->currentData().toInt(), option_->currentData().toString());
      } else {
        emit closeRequested();
      }
      since_click_.start();
      pending_->start(kRequestWaitMs);
      drawPort();
    });
  row->addWidget(open_);
  col->addLayout(row);

  // THE DRIVES: the power-on protocol (the user's design, 2026-11-27), a
  // strip as wide as the panel, at its bottom (added last, below). Its words
  // are kept short on purpose: Armado, Desarmado, En paro, Rearmar.
  //   grey       no arm: nothing to press
  //   red        Desarmado (every connection starts so): press to arm --
  //              drives on, the first HOME, the tool's initial
  //   amber      Armado, the first HOME not done yet
  //   green      Armado: press, in IDLE, to disarm, after a confirmation --
  //              to the rest posture, then the drives off
  //   dark red   En paro: the stop latched with the button down (or an
  //              alarm that blocks): nothing to press
  //   orange     Liberar paro: the stop can be released -- press to release
  //              it; the arm stays disarmed (J2 and J3 holding)
  //   orange     Rearmar: disarmed after a stop of an armed arm (rearm_due)
  //              -- press to arm it again: the check, every driver on, HOME
  //              first without the soft limits
  // What it shows comes from /system_state only: a press paints nothing.
  //   orange     also after a driver was changed by hand (drivers_by_hand):
  //              press to arm again, every driver on and HOME first (the
  //              same `enable` as arming)
  // What it shows comes from /system_state only (drivesLook): a press paints
  // nothing.
  drives_ = new QPushButton();
  drives_->setMinimumHeight(30);
  connect(drives_, &QPushButton::clicked, this, [this]() {
      switch (drivesLook(has_state_, last_state_).action) {
        case DrivesLook::REARM: emit rearmRequested(); break;
        case DrivesLook::DISABLE: emit disableRequested(); break;
        case DrivesLook::ENABLE: emit enableRequested(); break;
        default: break;
      }
    });

  // Second row: to what. The label and the list change with the port. The
  // rescan button goes HERE and not in the first row: what gets scanned again
  // is this list -- a cable just plugged in, a world just copied -- and the
  // three ports above do not change.
  auto * row2 = new QHBoxLayout();
  row2->setSpacing(4);
  e_option_ = new QLabel();
  row2->addWidget(e_option_);
  option_ = new NoWheelCombo();
  option_->setFocusPolicy(Qt::StrongFocus);
  row2->addWidget(option_, 1);
  rescan_ = new QToolButton();
  rescan_->setText(QString::fromUtf8("↻"));
  rescan_->setAutoRaise(true);
  connect(rescan_, &QToolButton::clicked, this,
    [this]() {emit rescanRequested(shownMode());});
  row2->addWidget(rescan_);
  // Only in the simulator: the folder the worlds come from, to copy a new one
  // in and press the rescan button.
  worlds_ = new QToolButton();
  worlds_->setAutoRaise(true);
  connect(worlds_, &QToolButton::clicked, this, &LinkPanel::worldsRequested);
  row2->addWidget(worlds_);
  col->addLayout(row2);

  help_ = new QLabel();
  help_->setWordWrap(true);
  help_->setStyleSheet(QLatin1String(kGreySmall));
  help_->setVisible(false);
  col->addWidget(help_);

  connect(port_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {drawOptions(); drawPort();});
  connect(option_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {
      const int m = PortState::index(shownMode());
      if (option_->isEnabled() && m >= 0) {
        chosen_[m] = option_->currentData().toString();
      }
      drawPort();
    });

  link_ = new QLabel();
  col->addWidget(link_);

  // The current step, as link_manager words it, and a busy bar while
  // something is under way: connection progress goes here, inline, and not in
  // a dialog.
  detail_ = new QLabel();
  detail_->setWordWrap(true);
  detail_->setStyleSheet(QLatin1String(kGreySmall));
  detail_->setVisible(false);
  col->addWidget(detail_);

  progress_ = new QProgressBar();
  progress_->setRange(0, 0);
  progress_->setTextVisible(false);
  progress_->setFixedHeight(6);
  progress_->setVisible(false);
  col->addWidget(progress_);

  button_ = new QLabel();
  button_->setStyleSheet(QLatin1String(kRed));
  button_->setVisible(false);
  col->addWidget(button_);

  frame_ = new QLabel();
  frame_->setStyleSheet(QStringLiteral("color: #666;"));
  col->addWidget(frame_);

  age_ = new QLabel();
  age_->setStyleSheet(QLatin1String(kGreySmall));
  col->addWidget(age_);

  how_ = new QLabel();
  how_->setWordWrap(true);
  how_->setStyleSheet(QStringLiteral(
      "background: #fff3cd; color: #5c4400; border: 1px solid #d9a520;"
      " border-radius: 3px; padding: 4px;"));
  how_->setVisible(false);
  col->addWidget(how_);

  // The real arm's firmware and whether it may be armed (/arm_readiness),
  // right above the strip that arms it: what it says is why the strip would
  // be refused. Only on USB and WiFi.
  firmware_ = new QLabel();
  firmware_->setWordWrap(true);
  firmware_->setStyleSheet(QLatin1String(kGreySmall));
  firmware_->setVisible(false);
  col->addWidget(firmware_);
  readiness_ = new QLabel();
  readiness_->setWordWrap(true);
  readiness_->setStyleSheet(QLatin1String(kRed));
  readiness_->setVisible(false);
  col->addWidget(readiness_);

  // The drives strip, at the bottom of the panel (built above).
  col->addWidget(drives_);

  retranslate();
}

QString LinkPanel::portName(uint8_t port) const
{
  const PortSide * l = portSide(port);
  return l != nullptr ? T(l->name) : QString();
}

uint8_t LinkPanel::shownMode() const
{
  // With a port set, the published one; without, the one the operator chose.
  if (has_port_ && port_state_.port != PortState::NONE) {
    return port_state_.port;
  }
  return static_cast<uint8_t>(port_->currentData().toInt());
}

void LinkPanel::refresh(const StateMsg & state)
{
  last_state_ = state;
  has_state_ = true;
  // Hidden, not emptied: an empty label still takes its line and leaves a gap
  // that looks like something is missing. And only while pressed: a line that
  // says "not pressed" all the time is a line nobody reads.
  button_->setText(T("estop_physical"));
  button_->setVisible(state.estop_hw);
  frame_->setText(T("active_frame_label").arg(QString::fromStdString(state.active_frame)));
  // Close also depends on whether there is motion, which arrives here.
  drawPort();
  drawLink();
  drawDrives();
}

void LinkPanel::drawDrives()
{
  const DrivesLook look = drivesLook(has_state_, last_state_);
  drives_->setText(T(look.key));
  drives_->setToolTip(T(look.tip));
  drives_->setEnabled(look.can);
  drives_->setStyleSheet(
    QStringLiteral("QPushButton { background-color: %1; color: white; font-weight: bold; "
                   "border: none; border-radius: 3px; padding: 4px; }"
                   "QPushButton:disabled { color: #e0e0e0; }")
    .arg(QLatin1String(look.colour)));
}

void LinkPanel::refreshReadiness(const ReadinessReading & readiness)
{
  readiness_state_ = readiness;
  drawReadiness();
}

void LinkPanel::drawReadiness()
{
  const auto & r = readiness_state_;
  // Only the real arm has a firmware to speak of, and only while connected:
  // the last one heard belongs to an arm nobody is talking to otherwise.
  const bool show = has_port_ && realArm(port_state_) &&
    port_state_.phase == PortState::CONNECTED && r.received;
  firmware_->setVisible(show);
  readiness_->setVisible(show && !r.ready);
  if (!show) {
    return;
  }
  firmware_->setText(r.firmware_known && !r.firmware.isEmpty()
    ? T("firmware_line").arg(r.firmware) : T("firmware_unknown"));
  if (r.ready) {
    return;
  }
  // The failing checks in this window's words; with none (no firmware, a
  // contract of another version, no status), arm_control's reason. The
  // reason, translated, goes on hover in both cases.
  QStringList checks;
  for (const auto & c : r.checks) {
    const QString key = checkKey(c);
    checks << (key.isEmpty() ? c : T(key));
  }
  readiness_->setText(checks.isEmpty()
    ? T("readiness_not_ready").arg(foreign_(r.reason))
    : T("readiness_checks").arg(checks.join(QStringLiteral(", "))));
  readiness_->setToolTip(foreign_(r.reason));
}

void LinkPanel::refreshPort(const PortState & port)
{
  // The phase changed: the request in flight got its answer and the button is
  // painted from what is published again. A republish in the same phase -- a
  // rescan, another detail -- does not count as an answer. But not sooner than
  // a double click after the first press: link_manager moves to CONNECTING in
  // about 100 ms, and the second click of a double click would land on the
  // freshly lit Close and cancel the connection the first one just asked for.
  if (pending_->isActive() && (!has_port_ || port.phase != port_state_.phase)) {
    const qint64 remaining = QApplication::doubleClickInterval() - since_click_.elapsed();
    if (remaining > 0) {
      pending_->start(static_cast<int>(remaining));
    } else {
      pending_->stop();
    }
  }
  port_state_ = port;
  has_port_ = true;
  // When a port closes, the first row goes back to the "choose" entry: the
  // next choice is the operator's, not a leftover of the last one.
  if (port.port != PortState::NONE) {
    had_port_ = true;
  } else if (port.phase == PortState::NO_PORT && had_port_) {
    had_port_ = false;
    const bool before = port_->blockSignals(true);
    port_->setCurrentIndex(0);
    port_->blockSignals(before);
  }
  drawPort();
  drawOptions();
  drawPort();
  drawLink();
  drawReadiness();
}

void LinkPanel::drawPort()
{
  using P = PortState;
  auto * model = qobject_cast<QStandardItemModel *>(port_->model());
  for (int i = 0; i < port_->count(); ++i) {
    const auto p = static_cast<uint8_t>(port_->itemData(i).toInt());
    const int k = P::index(p);
    if (k < 0) {
      port_->setItemText(i, T("port_select"));
      continue;
    }
    port_->setItemText(i, portName(p));
    const bool available = has_port_ && port_state_.available[k];
    if (model != nullptr) {
      auto * item = model->item(i);
      if (item != nullptr) {
        item->setEnabled(available);
        item->setToolTip(available ? QString()
          : T("port_unavailable").arg(foreign_(port_state_.reason[k])));
      }
    }
  }
  // With a port set, the drop-down shows THE PUBLISHED one, not the clicked
  // one.
  if (port_state_.port != P::NONE) {
    const int i = port_->findData(static_cast<int>(port_state_.port));
    if (i >= 0 && port_->currentIndex() != i) {
      const bool before = port_->blockSignals(true);
      port_->setCurrentIndex(i);
      port_->blockSignals(before);
    }
  }
  const bool no_port = has_port_ && port_state_.phase == P::NO_PORT;
  port_->setEnabled(no_port);
  option_->setEnabled(no_port);
  // Rescanning only makes sense with a port chosen and none set; otherwise it
  // goes dim.
  rescan_->setEnabled(no_port && P::index(shownMode()) >= 0);
  worlds_->setEnabled(no_port);
  // Every branch sets its text, its tooltip and whether it can be pressed. A
  // branch that left the tooltip alone would keep the last one set: the Close
  // help would show over "Closing...", and a Close dimmed by motion would not
  // say why.
  const bool in_flight = pending_->isActive();
  if (!has_port_) {
    open_->setText(T("port_open"));
    open_->setToolTip(T("port_no_system_help"));
    open_->setEnabled(false);
  } else if (no_port) {
    open_->setText(T("port_open"));
    const int k = P::index(static_cast<uint8_t>(port_->currentData().toInt()));
    // Open only with a port chosen and available and, if an option was
    // chosen, with that option available. With no option chosen it always
    // works: link_manager resolves the default one.
    bool ok = (k >= 0) && port_state_.available[k];
    const QString op = option_->currentData().toString();
    if (ok && !op.isEmpty()) {
      ok = false;
      for (const auto & o : port_state_.options[k]) {
        if (o.value == op) {
          ok = o.available;
        }
      }
    }
    // Left unchosen, link_manager opens the default -- and with every entry of
    // the list in grey there is none it could open: WiFi with this computer
    // off the arm's network. The button goes dim and says why, with the
    // reason of the first entry, instead of letting it be pressed to read a
    // rejection.
    QString blocked;
    if (ok && op.isEmpty() && !port_state_.options[k].empty()) {
      bool any = false;
      for (const auto & o : port_state_.options[k]) {
        any = any || o.available;
      }
      if (!any) {
        ok = false;
        blocked = T("port_unavailable").arg(foreign_(port_state_.options[k].front().reason));
      }
    }
    if (in_flight) {
      open_->setToolTip(T("port_requested_help"));
    } else if (!blocked.isEmpty()) {
      open_->setToolTip(blocked);
    } else {
      open_->setToolTip(ok ? T("port_open_help") : T("port_open_choose"));
    }
    open_->setEnabled(ok && !in_flight);
  } else if (port_state_.phase == P::CLOSING) {
    open_->setText(T("port_closing"));
    open_->setToolTip(T("port_closing_help"));
    open_->setEnabled(false);
  } else {
    open_->setText(T("port_close"));
    // Connected and with something moving, link_manager rejects disconnect
    // ("stop first"): closing is not stopping. The button says so by going
    // dim, from what /system_state publishes, instead of letting it be pressed
    // to read a rejection, and the tooltip says what to do. Lost or failed
    // always closes: there is nothing ROS sees moving.
    const bool moving = port_state_.phase == P::CONNECTED && has_state_ &&
      last_state_.motion_active;
    if (in_flight) {
      open_->setToolTip(T("port_requested_help"));
    } else if (moving) {
      open_->setToolTip(T("port_close_moving"));
    } else if (port_state_.phase == P::CONNECTING) {
      open_->setToolTip(T("port_close_connecting_help"));
    } else {
      open_->setToolTip(T("port_close_help"));
    }
    open_->setEnabled(!moving && !in_flight);
  }
}

void LinkPanel::drawOptions()
{
  using P = PortState;
  const uint8_t m = shownMode();
  const int k = P::index(m);
  const PortSide * l = portSide(m);
  // With no port chosen there is no second row to show: the "choose" state is
  // a single row, and the rest appears once the operator has said through
  // what.
  const bool has_mode = (l != nullptr);
  e_option_->setVisible(has_mode);
  option_->setVisible(has_mode);
  rescan_->setVisible(has_mode);
  worlds_->setVisible(has_mode && l->folder);
  if (!has_mode) {
    help_->setVisible(false);
    return;
  }
  e_option_->setText(T(l->option));
  rescan_->setToolTip(T(l->rescan));

  // The list is rebuilt whole from what is published. Signals are blocked so
  // that filling it does not count as an operator choice. The first entry is
  // the "choose" row; which value it takes if left like that is said by the
  // help line, not by the entry.
  const bool before = option_->blockSignals(true);
  option_->clear();
  option_->addItem(T("port_select"), QString());
  if (has_port_) {
    for (const auto & o : port_state_.options[k]) {
      const QString signal_strength = signalText(o.signal_dbm);
      option_->addItem(
        signal_strength.isEmpty() ? o.text : o.text + QStringLiteral("   ") + signal_strength, o.value);
    }
  }
  // With a port set it shows the option it was opened with; without, the last
  // thing the operator chose for that port, if it still exists. The one with a
  // port set arrives already resolved: opened with the default, it is
  // "arm_world.sdf" and not "-- choose --", which would look like nothing.
  QString present;
  if (has_port_ && port_state_.port != P::NONE) {
    present = port_state_.active_option;
  } else {
    present = chosen_[k];
  }
  int i = present.isEmpty() ? 0 : option_->findData(present);
  if (i < 0 && has_port_ && port_state_.port != P::NONE) {
    // With the port set it shows what it was opened with even when that is
    // missing from the list: "(the first to answer)" on WiFi with nobody in
    // sight.
    option_->addItem(present, present);
    i = option_->count() - 1;
  }
  option_->setCurrentIndex(i >= 0 ? i : 0);
  option_->blockSignals(before);
  drawHelp();
}

void LinkPanel::drawHelp()
{
  using P = PortState;
  const uint8_t m = shownMode();
  const int k = P::index(m);
  if (portSide(m) == nullptr || k < 0) {
    help_->setVisible(false);
    return;
  }
  // The items stay as drawOptions built them; only their state and the
  // translated reason are set here. Entry 0 is the "-- choose --" row, and
  // an entry past the published list is the option the port was opened with.
  auto * model = qobject_cast<QStandardItemModel *>(option_->model());
  const int published = has_port_ ? static_cast<int>(port_state_.options[k].size()) : 0;
  if (model != nullptr) {
    for (int i = 1; i < option_->count() && i <= published; ++i) {
      const auto & o = port_state_.options[k][i - 1];
      auto * item = model->item(i);
      if (item != nullptr) {
        item->setEnabled(o.available);
        item->setToolTip(o.available ? QString()
          : T("port_unavailable").arg(foreign_(o.reason)));
      }
    }
  }

  const QString default_label = has_port_ ? port_state_.default_label[k] : QString();
  const bool no_port = has_port_ && port_state_.phase == P::NO_PORT;
  QString help = has_port_ ? foreign_(port_state_.help[k]) : QString();
  if (!default_label.isEmpty() && !help.contains(default_label)) {
    help = (help.isEmpty() ? QString() : help + QLatin1Char(' '))
      + T("option_unchosen").arg(default_label);
  }
  // The signal of what an empty choice opens, when it has one: on WiFi, this
  // computer's own link to the arm's access point. It is read before pressing
  // Open, with the list still on "-- select --", so it goes on the help line
  // too and not only inside the closed drop-down.
  if (has_port_ && !default_label.isEmpty()) {
    for (const auto & o : port_state_.options[k]) {
      if (o.value == default_label || o.text == default_label) {
        const QString signal_strength = signalText(o.signal_dbm);
        if (!signal_strength.isEmpty()) {
          help += QStringLiteral("   ") + signal_strength;
        }
        break;
      }
    }
  }
  help_->setText(help);
  help_->setVisible(no_port && !help.isEmpty());
}

void LinkPanel::drawLink()
{
  using P = PortState;
  const QString name = portName(port_state_.port);
  QString text;
  const char * sheet = kGrey;
  bool busy = false;
  bool help = false;
  if (!has_port_) {
    // Without /link_state nothing is known about the port: nobody publishes
    // it, which means the system is missing, not the arm.
    text = T("no_system");
    sheet = "color: #6c757d;";
  } else {
    switch (port_state_.phase) {
      case P::NO_PORT:
        text = T("link_no_port");
        sheet = kGrey;
        break;
      case P::CONNECTING:
        text = T("link_connecting").arg(name);
        sheet = kAmber;
        busy = true;
        break;
      case P::CONNECTED:
        if (!has_state_) {
          // Port open and /system_state cut: what is missing is the system
          // -- mode_manager restarting --, not the arm. Saying "no link" and
          // sending the operator to check Gazebo would be sending them after
          // something that has not gone.
          text = T("no_system");
          sheet = "color: #6c757d;";
        } else if (last_state_.link_ok) {
          text = T("link_ok_label");
          sheet = kGreen;
        } else {
          text = T("link_no");
          sheet = kRed;
          help = true;
        }
        break;
      case P::LINK_LOST:
        text = T("link_lost").arg(name);
        sheet = kRed;
        busy = true;
        help = true;
        break;
      case P::CLOSING:
        text = T("link_closing");
        sheet = kGrey;
        busy = true;
        break;
      case P::FAILED:
        text = T("link_failed").arg(name);
        sheet = kRed;
        help = true;
        break;
      default:
        break;
    }
  }
  link_->setText(text);
  link_->setStyleSheet(QLatin1String(sheet));

  QString detail = foreign_(port_state_.detail);
  if (port_state_.phase == P::LINK_LOST && port_state_.attempt > 0) {
    detail = T("link_attempt")
      .arg(static_cast<int>(port_state_.attempt))
      .arg(static_cast<int>(port_state_.max_attempts))
      + QStringLiteral(" · ") + detail;
  }
  detail_->setText(detail);
  detail_->setVisible(has_port_ && !detail.isEmpty());
  progress_->setVisible(busy);
  // Only when it is missing: permanent connection instructions are noise 99 %
  // of the time and stop being read for the 1 % that matters.
  how_->setText(howToConnect());
  how_->setVisible(has_port_ && help && !how_->text().isEmpty());
}

void LinkPanel::markDisconnected()
{
  // Without /system_state nothing is known about the arm. About the port it
  // is: /link_state belongs to link_manager, not mode_manager, and still
  // holds. Clearing has_port_ here would leave the panel at NO SYSTEM with
  // Open and Close dim after the layer restarts: link_manager does not
  // republish a steady CONNECTED, and nothing would set it true again.
  has_state_ = false;
  retranslate();
}

void LinkPanel::setAge(double seconds)
{
  // While the system publishes, this is always the same -- the period -- and a
  // line that says the same thing all the time stops being read. It appears
  // when it starts to mean something.
  if (seconds < 1.5) {
    age_->setVisible(false);
    return;
  }
  age_->setText(T("link_since").arg(QStringLiteral("%1 s").arg(seconds, 0, 'f', 0)));
  age_->setVisible(true);
}

QString LinkPanel::howToConnect() const
{
  if (port_state_.phase == PortState::FAILED) {
    return T("link_how_failed").arg(portName(port_state_.port));
  }
  const PortSide * l = portSide(port_state_.port);
  if (l == nullptr) {
    return QString();
  }
  // Only the WiFi one has a placeholder: the network this computer must be on.
  const QString text = T(l->how);
  return text.contains(QLatin1String("%1")) ? text.arg(network_) : text;
}

void LinkPanel::redrawForeign()
{
  drawPort();
  drawHelp();
  drawLink();
  drawReadiness();
}

void LinkPanel::retranslate()
{
  setTitle(T("group_link"));
  e_port_->setText(T("port_connect_via"));
  worlds_->setText(T("worlds_button"));
  worlds_->setToolTip(T("worlds_help"));
  drawPort();
  drawOptions();
  drawPort();
  drawDrives();
  drawReadiness();
  if (has_state_) {
    refresh(last_state_);
    return;
  }
  button_->setVisible(false);
  frame_->setText(QString());
  age_->setVisible(false);
  drawLink();
}

// ------------------------------------------------------------------ alarms
AlarmsPanel::AlarmsPanel()
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(2);

  count_ = new Clickable();
  count_->setAlignment(Qt::AlignCenter);
  count_->setMinimumHeight(30);
  count_->setCursor(Qt::PointingHandCursor);
  connect(count_, &Clickable::pressed, this, &AlarmsPanel::pressed);
  QFont f;
  f.setBold(true);
  count_->setFont(f);
  col->addWidget(count_);

  hint_ = new QLabel();
  hint_->setStyleSheet(QLatin1String(kGreySmall));
  hint_->setAlignment(Qt::AlignCenter);
  col->addWidget(hint_);

  retranslate();
}

void AlarmsPanel::refresh(const std::vector<AlarmMsg> & alarms)
{
  alarms_ = alarms;
  draw();
}

void AlarmsPanel::draw()
{
  if (alarms_.empty()) {
    count_->setText(T("alarms_none"));
    count_->setStyleSheet(QLatin1String(kGrey));
    hint_->setText(QString());
    return;
  }
  // The WORST one sets the colour: a list with a notice and a block is not
  // yellow, because something is preventing the arm from moving.
  bool has_cut = false;
  bool all_notice = true;
  for (const auto & a : alarms_) {
    if (a.severity == StateMsg::SEVERITY_DEENERGISE) {
      has_cut = true;
    }
    if (a.severity != StateMsg::SEVERITY_NOTICE) {
      all_notice = false;
    }
  }
  const QString background = has_cut ? QStringLiteral("#6a040f")
    : (all_notice ? QStringLiteral("#d9a520") : QStringLiteral("#a4161a"));
  const QString letter = all_notice && !has_cut
    ? QStringLiteral("#000000") : QStringLiteral("#ffffff");

  count_->setText(T("alarms_present").arg(static_cast<int>(alarms_.size())));
  count_->setStyleSheet(
    QStringLiteral("background: %1; color: %2; border-radius: 3px;")
    .arg(background, letter));
  hint_->setText(T("alarms_view"));
}

void AlarmsPanel::retranslate()
{
  setTitle(T("group_alarms"));
  draw();
}

// ------------------------------------------------------------------ bubble
AlarmDialog::AlarmDialog(QWidget * parent, Bridge * bridge, bool has_restart)
: QDialog(parent), bridge_(bridge)
{
  setWindowFlags(Qt::Tool | Qt::WindowTitleHint | Qt::WindowCloseButtonHint);
  setModal(false);
  resize(420, 320);

  auto * col = new QVBoxLayout(this);

  auto * scroll = new QScrollArea();
  scroll->setWidgetResizable(true);
  body_ = new QLabel();
  body_->setWordWrap(true);
  body_->setTextFormat(Qt::RichText);
  body_->setAlignment(Qt::AlignTop);
  body_->setMargin(6);
  scroll->setWidget(body_);
  col->addWidget(scroll, 1);

  auto * row = new QHBoxLayout();
  clear_ = new QPushButton();
  connect(clear_, &QPushButton::clicked, this, &AlarmDialog::clearRequested);
  row->addWidget(clear_);

  restart_ = new QPushButton();
  connect(restart_, &QPushButton::clicked, this, &AlarmDialog::restartRequested);
  // With no restart command configured it is not offered: an installation
  // that has not said how it restarts must not be guessed at.
  restart_->setVisible(has_restart);
  row->addWidget(restart_);

  row->addStretch(1);
  close_ = new QPushButton();
  connect(close_, &QPushButton::clicked, this, &QDialog::hide);
  row->addWidget(close_);
  col->addLayout(row);

  retranslate();
}

void AlarmDialog::present(const std::vector<AlarmMsg> & alarms)
{
  alarms_ = alarms;
  draw();
}

void AlarmDialog::draw()
{
  if (alarms_.empty()) {
    body_->setText(QStringLiteral("<i>%1</i>").arg(T("alarms_none")));
    return;
  }
  QStringList pieces;
  for (const auto & a : alarms_) {
    QString severity_key, color;
    severity(a.severity, &severity_key, &color);
    QStringList block;
    block << QStringLiteral("<b>%1</b> &mdash; %2 <span style='color:%3'>[%4]</span>")
      .arg(T("alarm_header").arg(static_cast<int>(a.cause)), T(alarmKey(a.cause)),
      color, T(severity_key));
    // The detail and the action are written by whoever raised the alarm; the
    // system translator translates them, not the text table.
    if (!a.detail.empty()) {
      block << escapeHtml(bridge_->text(QString::fromStdString(a.detail)));
    }
    if (!a.action.empty()) {
      block << QStringLiteral("<i>%1</i>")
        .arg(escapeHtml(bridge_->text(QString::fromStdString(a.action))));
    }
    pieces << block.join(QStringLiteral("<br>"));
  }
  body_->setText(pieces.join(QStringLiteral("<hr>")));
}

void AlarmDialog::retranslate()
{
  setWindowTitle(T("alarms_dialog"));
  clear_->setText(T("alarm_clear"));
  restart_->setText(T("alarm_restart"));
  close_->setText(T("button_close"));
  draw();
}

}  // namespace barc_gui
