// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The side column of the Window: the status tab, the scroll wrapper and the
// column with the ribbon and the permanent block. The rest of the class is in
// window.cpp, window_updates.cpp, window_language.cpp, window_commands.cpp,
// window_restart.cpp, window_help.cpp and window_teach.cpp.

#include "barc_gui/window.hpp"

#include "barc_gui/alarms_panel.hpp"
#include "barc_gui/command_line.hpp"
#include "barc_gui/control_mode_panel.hpp"
#include "barc_gui/drivers_panel.hpp"
#include "barc_gui/joints_panel.hpp"
#include "barc_gui/link_panel.hpp"
#include "barc_gui/log_panel.hpp"
#include "barc_gui/mode_panel.hpp"
#include "barc_gui/motion_tab.hpp"
#include "barc_gui/nodes_panel.hpp"
#include "barc_gui/position_panel.hpp"

#include <QCheckBox>
#include <QFrame>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QScrollArea>
#include <QTabBar>
#include <QVBoxLayout>
#include "barc_gui/texts.hpp"

namespace barc_gui
{

namespace
{
// NOT WIRED IN. Nothing reads this. It was a fixed width for the side column,
// which takes its width from Column's sizeHint plus kColumnSlack. Missing: a
// caller; Column does not use a fixed width.
constexpr int kColumnWidth = 340;

// Slack for the column, shared between both sides.
//
// The width comes from the sizeHint, and a sizeHint is what a widget SAYS it
// needs. Between saying it and painting it there is room for a font other than
// the one here, a translation longer than the measured one -- English and
// Spanish do not take the same room and the window switches language live --
// or a vertical scroll bar that appears as the content grows and eats its own
// width. Any of the three leaves the column a hair short, and a hair short
// looks as bad as fifty pixels short.
constexpr int kColumnSlack = 26;

/// The side column: whatever its content asks for, plus the slack.
/**
 * Added in the sizeHint and not as a layout margin on purpose. As a margin it
 * would be twenty-six pixels of visible gap around the panels; here the extra
 * width goes INSIDE the tab, which is where it is needed, and the stretches
 * each grid already has share it out.
 *
 * Also in minimumSizeHint: if it were only in the sizeHint, the splitter could
 * shrink the column below it and bring the problem back.
 */
class Column : public QWidget
{
public:
  using QWidget::QWidget;

  QSize sizeHint() const override
  {
    QSize s = QWidget::sizeHint();
    s.setWidth(s.width() + kColumnSlack);
    return s;
  }

  QSize minimumSizeHint() const override
  {
    QSize s = QWidget::minimumSizeHint();
    s.setWidth(s.width() + kColumnSlack);
    return s;
  }
};
}  // namespace

// ---------------------------------------------------------------- column
QWidget * Window::withScroll(QWidget * content)
{
  // The content of a tab scrolls; the frame does not grow. Without this, a
  // panel that appears stretches the window, and the window ends up running
  // off the screen precisely when something is going wrong.
  auto * scroll = new QScrollArea();
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  scroll->setWidget(content);
  return scroll;
}

QWidget * Window::buildStatusTab()
{
  auto * w = new QWidget();
  auto * col = new QVBoxLayout(w);
  col->setContentsMargins(4, 6, 4, 4);
  col->setSpacing(6);

  mode_ = new ModePanel([this](const QString & s) {return bridge_->text(s);});
  connect(mode_, &ModePanel::pressed, this, &Window::showBlockingAlarm);
  col->addWidget(mode_);

  alarms_ = new AlarmsPanel();
  connect(alarms_, &AlarmsPanel::pressed, this, &Window::showAlarms);
  col->addWidget(alarms_);

  // The link goes before the position: this menu says HOW the arm is, and
  // where it is comes second here.
  link_ = new LinkPanel(bridge_->armNetwork(),
    [this](const QString & s) {return bridge_->text(s);});
  // Open, close and rescan are gate actions, like the estop. Nothing is
  // painted for pressing them: the panel changes when /link_state says so.
  connect(link_, &LinkPanel::openRequested, this, [this](int port, QString option) {
      QString arg = portWord(port);
      if (!option.isEmpty()) {
        arg += QLatin1Char(' ') + option;
      }
      bridge_->request(QStringLiteral("connect"), arg);
    });
  connect(link_, &LinkPanel::closeRequested, this,
    [this]() {bridge_->request(QStringLiteral("disconnect"));});
  connect(link_, &LinkPanel::rescanRequested, this,
    [this](int port) {bridge_->request(QStringLiteral("rescan"), portWord(port));});
  // Opening the worlds folder is a desktop matter, not an arm one: the screen
  // does it by itself, with the path link_manager publishes.
  connect(link_, &LinkPanel::worldsRequested, this,
    [this]() {bridge_->openWorldsFolder();});
  // The drives: enabling asks nothing (the arm only goes HOME); disabling
  // asks first, because the real arm drops on its links when they go off.
  connect(link_, &LinkPanel::enableRequested, this,
    [this]() {bridge_->request(QStringLiteral("enable"));});
  // Rearm is the door's `estop` with the stop latched: it rearms, and if the
  // arm was armed, arms it again and sends it HOME without the soft limits.
  connect(link_, &LinkPanel::rearmRequested, this,
    [this]() {bridge_->request(QStringLiteral("estop"));});
  connect(link_, &LinkPanel::disableRequested, this, [this]() {
      QMessageBox ask(this);
      ask.setWindowTitle(T("drives_confirm_title"));
      ask.setText(T("drives_confirm"));
      ask.setIcon(QMessageBox::Question);
      auto * yes = ask.addButton(T("button_yes"), QMessageBox::YesRole);
      ask.addButton(T("button_no"), QMessageBox::NoRole);
      ask.exec();
      if (ask.clickedButton() == yes) {
        bridge_->request(QStringLiteral("disable"));
      }
    });
  col->addWidget(link_);

  position_ = new PositionPanel();
  col->addWidget(position_);

  joints_ = new JointsPanel();
  // A new zero for one encoder: asked first, sent only on an explicit yes.
  // No is the default button, and closing the question is a no.
  connect(joints_, &JointsPanel::zeroRequested, this, [this](int joint) {
      QMessageBox ask(this);
      ask.setWindowTitle(T("zero_confirm_title").arg(joint));
      ask.setText(T("zero_confirm").arg(joint));
      ask.setIcon(QMessageBox::Warning);
      auto * yes = ask.addButton(T("button_yes"), QMessageBox::YesRole);
      auto * no = ask.addButton(T("button_no"), QMessageBox::NoRole);
      ask.setDefaultButton(no);
      ask.setEscapeButton(no);
      ask.exec();
      if (ask.clickedButton() == yes) {
        joints_->startZero(joint);
        bridge_->zeroJoint(joint);
      }
    });
  col->addWidget(joints_);

  // The nodes are diagnostics: useful when something goes wrong, noise the
  // rest of the time. Behind a switch rather than out of the program. The
  // drivers one by one go behind the same switch: a tool for the bench, not
  // for working.
  advanced_ = new QCheckBox();
  col->addWidget(advanced_);
  drivers_ = new DriversPanel();
  drivers_->setVisible(false);
  connect(advanced_, &QCheckBox::toggled, drivers_, &QWidget::setVisible);
  // One driver by hand: warned first, sent only on an explicit yes. It goes
  // through the door like any command: Bridge::setDriver sends `set_driver`.
  connect(drivers_, &DriversPanel::driverRequested, this, [this](int joint, bool on) {
      QMessageBox ask(this);
      ask.setWindowTitle(T("drv_confirm_title").arg(joint));
      ask.setText(T(on ? "drv_confirm_on" : "drv_confirm_off").arg(joint));
      ask.setIcon(QMessageBox::Warning);
      auto * yes = ask.addButton(T("button_yes"), QMessageBox::YesRole);
      auto * no = ask.addButton(T("button_no"), QMessageBox::NoRole);
      ask.setDefaultButton(no);
      ask.setEscapeButton(no);
      ask.exec();
      if (ask.clickedButton() == yes) {
        bridge_->setDriver(joint, on);
      }
    });
  // Every driver on or off by hand: warned first (on: the arm stays
  // DISARMED, and the board refuses zeros and control modes while all six
  // are on; off: J2 and J3 go too, the arm may drop), sent only on yes.
  connect(drivers_, &DriversPanel::allDriversRequested, this, [this](bool on) {
      QMessageBox ask(this);
      ask.setWindowTitle(T("drv_all_confirm_title"));
      ask.setText(T(on ? "drv_all_confirm_on" : "drv_all_confirm_off"));
      ask.setIcon(QMessageBox::Warning);
      auto * yes = ask.addButton(T("button_yes"), QMessageBox::YesRole);
      auto * no = ask.addButton(T("button_no"), QMessageBox::NoRole);
      ask.setDefaultButton(no);
      ask.setEscapeButton(no);
      ask.exec();
      if (ask.clickedButton() == yes) {
        bridge_->setAllDrivers(on);
      }
    });
  col->addWidget(drivers_);
  // Each joint's control mode: its own box behind the same switch, a tool for
  // the bench too. Asked first, sent through the door only on an explicit yes.
  control_mode_ = new ControlModePanel();
  control_mode_->setVisible(false);
  connect(advanced_, &QCheckBox::toggled, control_mode_, &QWidget::setVisible);
  connect(control_mode_, &ControlModePanel::modeRequested, this, [this](unsigned mask) {
      QStringList closed, open;
      for (int j = 0; j < 6; ++j) {
        ((mask & (1u << j)) ? closed : open) << QStringLiteral("J%1").arg(j + 1);
      }
      const QString none = T("ctl_none");
      QMessageBox ask(this);
      ask.setWindowTitle(T("ctl_confirm_title"));
      ask.setText(T("ctl_confirm")
        .arg(closed.isEmpty() ? none : closed.join(QStringLiteral(", ")),
        open.isEmpty() ? none : open.join(QStringLiteral(", "))));
      ask.setIcon(QMessageBox::Warning);
      auto * yes = ask.addButton(T("button_yes"), QMessageBox::YesRole);
      auto * no = ask.addButton(T("button_no"), QMessageBox::NoRole);
      ask.setDefaultButton(no);
      ask.setEscapeButton(no);
      ask.exec();
      if (ask.clickedButton() == yes) {
        control_mode_->startApply(mask);
        bridge_->setControlMode(mask);
      }
    });
  col->addWidget(control_mode_);
  nodes_ = new NodesPanel([this](const QString & s) {return bridge_->text(s);});
  nodes_->setVisible(false);
  connect(advanced_, &QCheckBox::toggled, nodes_, &QWidget::setVisible);
  col->addWidget(nodes_);

  col->addStretch(1);
  return w;
}

QWidget * Window::buildColumn()
{
  auto * w = new Column();
  // NO WIDTH CAP, and that is the whole rule: the column asks for what its
  // content needs. A hand-written cap has to be raised every time a tab grows,
  // and the day it is not, the overflow is clipped without warning -- the
  // goal grid of the Motion tab runs off the edge -- and there is no way to
  // notice except by looking at the window.
  //
  // Fixed horizontally: the width IS the sizeHint, no more and no less. A
  // QTabWidget takes the width of its WIDEST page, not of the one on show, and
  // that suits here twice over -- the column does not change width when the
  // tab changes, which would move the panels under the mouse of whoever is
  // working; and every tab, the Tool tab included, brings the width it needs
  // without anything here having to know it.
  w->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Preferred);
  auto * col = new QVBoxLayout(w);
  col->setContentsMargins(2, 2, 2, 2);
  col->setSpacing(6);

  ribbon_ = new QTabWidget();
  ribbon_->setDocumentMode(true);
  // Without its row of tabs: the top bar is what picks them. It stays for the
  // stacking, which is all that was needed from it.
  ribbon_->tabBar()->hide();
  ribbon_->addTab(withScroll(buildStatusTab()), QString());
  // NO withScroll: this tab carries its own scroll inside, because the mode
  // banner is anchored outside it. Wrapping it in another would give two
  // scrolling areas, one inside the other.
  motion_ = new MotionTab(bridge_);
  // The panel does not reach the event log on its own, and giving it one of
  // its own would be a second place where messages come out.
  connect(motion_, &MotionTab::notice, this,
    [this](int level, QString key, QString a1, QString a2) {
      log_->addOwn(level, key, a1, a2);
    });
  // Changing unit is like changing language: the whole window is repainted,
  // because there are angles in the status tab and in the motion tab and both
  // have to say the same.
  connect(motion_, &MotionTab::unitChanged, this,
    [this]() {retranslate();});
  ribbon_->addTab(motion_, QString());
  // NO withScroll either: the mode is anchored on top here too, and the
  // steps table scrolls on its own.
  routines_ = new RoutinesTab(bridge_);
  connect(routines_, &RoutinesTab::notice, this,
    [this](int level, QString key, QString a1, QString a2) {
      log_->addOwn(level, key, a1, a2);
    });
  ribbon_->addTab(routines_, QString());
  tool_ = new ToolTab(bridge_);
  connect(tool_, &ToolTab::notice, this,
    [this](int level, QString key, QString a1, QString a2) {
      log_->addOwn(level, key, a1, a2);
    });
  // NO withScroll: the mode is anchored on top here too, and the page
  // scrolls on its own under it.
  ribbon_->addTab(tool_, QString());
  col->addWidget(ribbon_, 1);

  // Everything below this rule is permanent: it does not change with the tab
  // and does not move with the scroll. The rule says it without explaining it.
  auto * rule = new QFrame();
  rule->setFrameShape(QFrame::HLine);
  rule->setFrameShadow(QFrame::Sunken);
  col->addSpacing(2);
  col->addWidget(rule);
  col->addSpacing(2);

  auto * buttons = new QHBoxLayout();
  buttons->setSpacing(4);
  b_home_ = new QPushButton();
  connect(b_home_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("home"));});
  buttons->addWidget(b_home_);
  b_zero_ = new QPushButton();
  // Always set, never remove: pressing it again REDEFINES it, which is what is
  // really done. Going back to absolute is not an operation.
  connect(b_zero_, &QPushButton::clicked, this,
    [this]() {
      bridge_->request(QStringLiteral("set_zero"),
      zero_rot_->isChecked() ? QStringLiteral("rot") : QString());
    });
  buttons->addWidget(b_zero_);
  col->addLayout(buttons);

  // One zero PER AXIS, under the whole zero and above the estop. That is how a
  // real part is set up: touch one face with the tip and zero only that
  // coordinate, then another face and another axis. Always setting all three
  // would demand placing the tip on an exact corner that often does not exist
  // or cannot be reached, and that is where eyeballed zeros come from.
  //
  // With milling-machine notation -- X=0 -- because it is already in people's
  // heads and needs no explaining. They sit right next to the whole-zero
  // button, which is what gives them context.
  auto * zeros = new QHBoxLayout();
  zeros->setSpacing(4);
  static const char * const kZeroAxes[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    const QString axis = QString::fromLatin1(kZeroAxes[i]);
    auto * b = new QPushButton(axis.toUpper() + QStringLiteral("=0"));
    connect(b, &QPushButton::clicked, this,
      [this, axis]() {
        bridge_->request(QStringLiteral("set_zero"),
        zero_rot_->isChecked() ? axis + QStringLiteral(";rot") : axis);
      });
    b_zero_axis_[i] = b;
    zeros->addWidget(b);
  }
  // SURFACE NORMAL: the axes too, or not. Off, the zero keeps base_link's
  // axes and the arm moves as it always did; on, it takes the TCP's
  // orientation, for a tilted face or one whose angle is not known. A choice
  // and not a rule because turning the axes changes how every jog and goal
  // moves the arm.
  zero_rot_ = new QCheckBox();
  zeros->addWidget(zero_rot_);
  col->addLayout(zeros);

  // Always visible, never disabled. An estop that can be switched off is not
  // an estop, and neither is one you have to go and find in a tab.
  estop_ = new QPushButton();
  estop_->setMinimumHeight(56);
  connect(estop_, &QPushButton::clicked, this, &Window::estopPressed);
  col->addWidget(estop_);

  log_ = new LogPanel([this](const QString & s) {return bridge_->text(s);});
  col->addWidget(log_);

  command_ = new CommandLine();
  connect(command_, &QLineEdit::returnPressed, this, &Window::sendCommand);
  col->addWidget(command_);

  return w;
}

}  // namespace barc_gui
