// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// LinkPanel: the port, the link state and the drives strip. Its constructor,
// refreshes and texts are here; the painting is in link_panel_draw.cpp.

#include "barc_gui/link_panel.hpp"

#include <functional>
#include <utility>

#include <QApplication>
#include <QComboBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QString>
#include <QStringList>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include "barc_gui/link_port.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/status_look.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/status_logic.hpp"

namespace barc_gui
{

using StateMsg = barc_interfaces::msg::SystemState;

namespace
{

/// How long an Open/Close waits for an answer before the button lights up
/// again. A rejection from the gate does not change the phase, and the button
/// cannot stay dim forever because of it.
constexpr int kRequestWaitMs = 3000;

}  // namespace

// -------------------------------------------------------------------- link

/// See link_panel.hpp.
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

  // THE DRIVES: the power-on protocol, a strip as wide as the panel, at its
  // bottom (added last, below). Its words are kept short on purpose: Armado,
  // Desarmado, En paro, Rearmar. What it says, its colour and what pressing it
  // asks for are decided by drivesLook (status_logic.hpp) from /system_state
  // only: a press paints nothing.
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

}  // namespace barc_gui
