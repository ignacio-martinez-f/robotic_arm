// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include "barc_gui/window.hpp"

#include "barc_gui/command_line.hpp"
#include "barc_gui/commands.hpp"
#include "barc_gui/fonts.hpp"
#include "barc_gui/log_panel.hpp"
#include "barc_gui/mode_panel.hpp"

#include <QActionGroup>
#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QCloseEvent>
#include <QDateTime>
#include <QDesktopServices>
#include <QDialog>
#include <QTimer>
#include <QEventLoop>
#include <QFrame>
#include <QHBoxLayout>
#include <QIcon>
#include <QMenuBar>
#include <QMessageBox>
#include <QPainter>
#include <QProcess>
#include <QRegularExpression>
#include <QScrollArea>
#include <QShortcut>
#include <QSplitter>
#include <QStatusBar>
#include <QTabBar>
#include <QToolBar>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "barc_gui/units.hpp"

namespace barc_gui
{

namespace
{
constexpr int kMenuIconHeight = 18;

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

/// The edge of the page: a one-pixel rule that breaks under the current tab.
/**
 * Drawn BY HAND because a style sheet cannot produce it. Two routines fail, so
 * they are not worth trying again:
 *
 *   - `border-bottom` on the QToolBar plus a negative `margin-bottom` on the
 *     checked button, so it covers the rule. The bar IGNORES the negative
 *     margin: measured on a screenshot, the button still ends three pixels
 *     above the rule.
 *   - one `border-bottom` per button, so that together they form the rule. It
 *     leaves the line in pieces: it breaks in the gap between buttons and does
 *     not reach the right edge of the window, where there are no buttons.
 *
 * Painting it is four lines and does not depend on the desktop style.
 */
class PageRule : public QWidget
{
public:
  PageRule(const std::vector<QToolButton *> & buttons, QWidget * parent)
  : QWidget(parent), buttons_(buttons)
  {
    setFixedHeight(1);
  }

protected:
  void paintEvent(QPaintEvent *) override
  {
    QPainter painter(this);
    painter.fillRect(rect(), QColor(0, 0, 0));
    for (auto * b : buttons_) {
      if (!b->isChecked()) {
        continue;
      }
      // The gap goes between the side borders of the tab, not over them: if
      // they were eaten, the tab would be open at the sides and would stop
      // reading as a tab.
      const int x = b->mapTo(window(), QPoint(0, 0)).x()
        - mapTo(window(), QPoint(0, 0)).x();
      painter.fillRect(x + 1, 0, b->width() - 2, 1, palette().window());
    }
  }

private:
  std::vector<QToolButton *> buttons_;
};

/// A set of the package's icons, in every size there is.
/**
 * ALL of them are loaded and Qt picks the right one for each place. Giving it
 * a single one and letting it scale smears the edges precisely on the small
 * ones, which are the most looked at. If they are missing, an empty icon comes
 * back: going without an icon is cosmetic, and an interface that does not
 * start because of it would be far worse.
 */
QIcon programIcon()
{
  QIcon icon;
  try {
    const std::string folder =
      ament_index_cpp::get_package_share_directory("barc_gui") + "/icons/";
    for (int px : {16, 32, 48, 64, 128, 256, 512}) {
      const QString path =
        QString::fromStdString(folder) + QStringLiteral("arm6dof_%1.png").arg(px);
      if (QFile::exists(path)) {
        icon.addFile(path, QSize(px, px));
      }
    }
  } catch (const std::exception &) {
    // No installed package: carry on without an icon.
  }
  return icon;
}
}  // namespace

Window::Window(Bridge * bridge)
: bridge_(bridge)
{
  // Set even though some desktops ignore it -- the taskbar keeps showing Qt's
  // generic icon -- because it is the proper way to say which icon belongs to
  // the window, and other desktops do use it. What is NOT done is chase it
  // with more icon variants.
  setWindowIcon(programIcon());

  // Before building anything: widgets ask for their text when they are born.
  t().change(bridge_->initialLanguage());

  resize(1180, 780);
  buildMenus();

  auto * splitter = new QSplitter(Qt::Horizontal);
  splitter->addWidget(buildColumn());

  // The fixed frame of the view is the same one the tip is measured from: two
  // different frames would have the number and the drawing talk about
  // different origins without anything announcing it.
  view_ = new View(bridge_->baseFrame(), bridge_->tcpFrame());
  splitter->addWidget(view_);

  // NO setSizes. The split comes from what each side asks for: the column
  // stays at its sizeHint -- it is Fixed horizontally, so it does not stretch
  // -- and the 3D view takes everything else through the stretch factor.
  // Giving the column a starting width here would be a hand-written number,
  // and it would lie as soon as a tab grew.
  splitter->setStretchFactor(1, 1);
  setCentralWidget(splitter);

  connect(bridge_, &Bridge::stateReceived, this, &Window::onState);
  connect(bridge_, &Bridge::eventReceived, this, &Window::onEvent);
  connect(bridge_, &Bridge::connectionChanged, this, &Window::onConnectionChanged);
  connect(bridge_, &Bridge::ownLine, this, &Window::onOwnLine);
  connect(bridge_, &Bridge::alarmsChanged, this, &Window::onAlarms);
  connect(bridge_, &Bridge::jointsChanged, this, &Window::onJoints);
  connect(bridge_, &Bridge::tcpChanged, this, &Window::onTcp);
  connect(bridge_, &Bridge::nodesChanged, this, &Window::onNodes);
  connect(bridge_, &Bridge::translationsReady, this, &Window::onTranslationsReady);
  connect(bridge_, &Bridge::portChanged, this, &Window::onPort);
  // The real arm's own: whether it may be armed, its encoders, and the
  // answer to a zero.
  connect(bridge_, &Bridge::readinessChanged, link_, &LinkPanel::refreshReadiness);
  connect(bridge_, &Bridge::readinessChanged, drivers_, &DriversPanel::refreshReadiness);
  connect(bridge_, &Bridge::encodersChanged, joints_, &JointsPanel::refreshEncoders);
  connect(bridge_, &Bridge::readinessChanged, control_mode_,
    &ControlModePanel::refreshReadiness);
  connect(bridge_, &Bridge::encodersChanged, control_mode_,
    &ControlModePanel::refreshEncoders);
  connect(bridge_, &Bridge::controlModeAnswered, control_mode_,
    [this](bool answered, bool success, QString) {
      control_mode_->applyAnswered(answered, success);
    });
  connect(bridge_, &Bridge::zeroAnswered, joints_,
    [this](int joint, bool, bool, QString) {joints_->zeroAnswered(joint);});
  // With no port connected there is no /robot_description to draw, and a
  // black viewer with no explanation looks broken: the view says so itself.
  connect(bridge_, &Bridge::portChanged, view_, &View::onPort);
  // Each connection is a session: RViz resets its time. Through Qt's queue on
  // purpose, like the connection step, so both arrive in the order Bridge
  // emits them: first the session, then the step that turns the model on.
  // resetTime() belongs to RViz and is only called on the Qt thread.
  connect(bridge_, &Bridge::sessionStarted, view_, &View::onSessionStarted,
    Qt::QueuedConnection);

  // The alarm bubble is built now, even though it is not shown: creating it
  // on the click would make it appear late precisely when time is short.
  dialog_ = new AlarmDialog(this, bridge_, !bridge_->restartCommand().isEmpty());
  connect(dialog_, &AlarmDialog::clearRequested, this,
    [this]() {bridge_->request(QStringLiteral("clear_alarm"));});
  connect(dialog_, &AlarmDialog::restartRequested, this, &Window::restartLayer);

  // Teaching: the recording mark in the three mode bands, and the box that
  // stands in for the Teach page over the view.
  teach_mini_ = new TeachMini(bridge_, this);
  teach_mini_->anchorTo(view_);
  connect(bridge_, &Bridge::teachChanged, this, &Window::onTeach);
  connect(mode_, &ModePanel::recordingPressed, this, &Window::goTeach);
  connect(motion_, &MotionTab::recordingPressed, this, &Window::goTeach);
  connect(routines_, &RoutinesTab::recordingPressed, this, &Window::goTeach);
  connect(routines_, &RoutinesTab::pageChanged, this, &Window::placeTeachMini);
  connect(ribbon_, &QTabWidget::currentChanged, this, &Window::placeTeachMini);

  pad_map_ = new PadMap(this);
  pad_map_->anchorTo(view_);
  connect(pad_map_, &PadMap::closed, this, [this]() {a_pad_map_->setChecked(false);});
  connect(bridge_, &Bridge::padChanged, pad_map_, &PadMap::setPad);
  connect(bridge_, &Bridge::padInput, pad_map_, &PadMap::setInput);
  // The pad pressing the Goals box's buttons.
  connect(bridge_, &Bridge::padRequest, motion_, &MotionTab::padRequest);
  connect(bridge_, &Bridge::nodesChanged, pad_map_, &PadMap::setNodes);

  // The corner repeats the position and the orientation so they are in sight
  // with any tab open, not only with the status one.
  corner_ = new QLabel();
  corner_->setFont(mono(9));
  // Room before the fps beside it, which would otherwise read as one more
  // value of the line.
  corner_->setContentsMargins(0, 0, 16, 0);
  statusBar()->addPermanentWidget(corner_);

  // At the far right, and the same colour as the coordinates beside it: in
  // grey it could not be read. It shows when the view stalls, which is exactly
  // when one wonders whether the arm stopped or only the drawing did.
  fps_ = new QLabel();
  fps_->setFont(mono(9));
  statusBar()->addPermanentWidget(fps_);
  connect(view_, &View::fpsChanged, this, &Window::onFpsChanged);

  // THE ROUTINE IN PROGRESS FROM THE KEYBOARD, with any tab open: P or Space
  // pause it and resume it, like one button, and M stops it, beside Space
  // under the thumb. None of them starts a routine: a key pressed by accident
  // must not move the arm, and starting is the play button's. Typing in the
  // command line or in a number box keeps its letters and its spaces: those
  // widgets take the keys before a shortcut does.
  for (const auto key : {Qt::Key_P, Qt::Key_Space}) {
    auto * s = new QShortcut(QKeySequence(key), this);
    connect(s, &QShortcut::activated, routines_, &RoutinesTab::togglePlayback);
  }
  auto * stop_key = new QShortcut(QKeySequence(Qt::Key_M), this);
  connect(stop_key, &QShortcut::activated, routines_, &RoutinesTab::stopPlayback);

  retranslate();
}

// ------------------------------------------------------------------ menus
void Window::buildMenus()
{
  // ONE single strip on top with everything: the icon, the drop-down menus and
  // the tabs.
  //
  // It is a QToolBar and not the menu bar. Two alternatives do not work, in
  // case someone tries them again:
  //
  //   1. A checkable QAction in QMenuBar. Qt's style sheet does NOT accept
  //      `:checked` on `QMenuBar::item` -- only `:selected` and `:pressed` --
  //      so the check shows while the mouse is over it and goes out on
  //      release, whatever one does with the style.
  //   2. A QToolButton inside a QWidgetAction added to QMenuBar. It takes its
  //      room and IS NOT PAINTED: the bar is left with a blank gap between
  //      File and Extras.
  //
  // A QToolBar is made to carry QToolButton, honours `:checked` and gives
  // exactly the strip wanted. The drop-down menus are still QMenu; the only
  // thing that changes is who opens them.
  auto * bar = new QToolBar(this);
  bar->setObjectName(QStringLiteral("top_bar"));
  bar->setMovable(false);
  bar->setFloatable(false);
  bar->setToolButtonStyle(Qt::ToolButtonTextOnly);
  bar->setStyleSheet(QStringLiteral(
      "QToolBar { border: none; spacing: 2px; padding: 3px 2px 0px 2px; }"
      "QToolButton { padding: 5px 10px; border: 1px solid transparent;"
      "  border-radius: 3px; background: transparent; }"
      "QToolButton:hover { background: #e2e2e2; }"
      // The checked one BREAKS that rule. Its bottom side is not missing: it
      // is painted in the background colour and reaches one pixel further
      // down -- the negative margin -- to cover the page edge right where it
      // sits. That way the tab and the panel are one continuous surface and
      // the others stay behind, which is what a folder tab does.
      //
      // Painting the background instead of leaving the side transparent
      // matters: with transparent, the black rule would show underneath and
      // the continuity would break exactly where it has to be whole.
      "QToolButton:checked { background: palette(window);"
      "  border: 1px solid #000000; border-bottom-color: palette(window);"
      "  border-top-left-radius: 4px; border-top-right-radius: 4px;"
      "  border-bottom-left-radius: 0px; border-bottom-right-radius: 0px; }"
      "QToolButton:checked:hover { background: palette(window); }"
      "QToolButton::menu-indicator { image: none; }"));
  // The strip is the bar PLUS the rule, stuck together with no spacing, placed
  // where the menu bar would go. That way the rule sits right under the
  // buttons and the tab can break it.
  auto * strip = new QWidget();
  auto * strip_col = new QVBoxLayout(strip);
  strip_col->setContentsMargins(0, 0, 0, 0);
  strip_col->setSpacing(0);
  strip_col->addWidget(bar);
  setMenuWidget(strip);

  // The icon, at the far left and in the same row. The name is not repeated:
  // the title bar already carries it.
  auto * mark = new QLabel();
  mark->setContentsMargins(6, 0, 8, 0);
  const QPixmap pm = programIcon().pixmap(QSize(kMenuIconHeight, kMenuIconHeight));
  if (!pm.isNull()) {
    mark->setPixmap(pm);
  }
  bar->addWidget(mark);

  // A drop-down menu of the strip: from outside it behaves like a menu entry.
  auto attachMenu = [bar](QMenu * menu) {
      auto * b = new QToolButton();
      b->setMenu(menu);
      b->setPopupMode(QToolButton::InstantPopup);
      b->setAutoRaise(true);
      b->setFocusPolicy(Qt::NoFocus);
      bar->addWidget(b);
      return b;
    };

  // ---------------------------------------------------------------- File
  // WHAT ACTS ON FILES AND FOLDERS, by convention: the folders the system
  // reads and writes, then the language, then leaving. The folder buttons of
  // the tabs stay where they are; this is the one place that has them all.
  m_file_ = new QMenu(this);
  m_file_->setToolTipsVisible(true);
  b_file_ = attachMenu(m_file_);
  a_routines_folder_ = m_file_->addAction(QString());
  connect(a_routines_folder_, &QAction::triggered, this, [this]() {
      if (!routines_->openFolder()) {
        log_->addOwn(1, QStringLiteral("file_folder_unknown"), QString(), QString());
      }
    });
  a_worlds_folder_ = m_file_->addAction(QString());
  connect(a_worlds_folder_, &QAction::triggered, this,
    [this]() {bridge_->openWorldsFolder();});
  a_logs_folder_ = m_file_->addAction(QString());
  a_logs_folder_->setVisible(!bridge_->logFolder().isEmpty());
  connect(a_logs_folder_, &QAction::triggered, this,
    [this]() {openPath(bridge_->logFolder());});
  m_file_->addSeparator();

  m_language_ = m_file_->addMenu(QString());
  auto * group = new QActionGroup(this);
  group->setExclusive(true);
  for (std::size_t i = 0; i < kNumLanguages; ++i) {
    const auto language = static_cast<Language>(i);
    auto * action = new QAction(name(language), this);
    action->setCheckable(true);
    action->setChecked(language == t().language());
    connect(action, &QAction::triggered, this, [this, language]() {changeLanguage(language);});
    group->addAction(action);
    m_language_->addAction(action);
    a_language_[i] = action;
  }

  a_quit_ = new QAction(this);
  a_quit_->setShortcut(QKeySequence(QStringLiteral("Ctrl+Q")));
  connect(a_quit_, &QAction::triggered, this, &Window::close);
  m_file_->addSeparator();
  m_file_->addAction(a_quit_);

  // ---------------------------------------------------------------- tabs
  // They go HERE and not in a separate row: they are navigation just like
  // File or Help, and having them at two heights splits the bar into two
  // things that do the same job. The order is the order of the work: how the
  // arm is, moving it, what it is told to do on its own, and with what.
  //
  // Checkable and in an exclusive group, so the strip says which one is
  // current. A selector that does not show the selection forces a look at the
  // content to find out.
  auto * context_group = new QButtonGroup(this);
  context_group->setExclusive(true);
  for (int i = 0; i < 4; ++i) {
    auto * b = new QToolButton();
    b->setCheckable(true);
    b->setAutoRaise(true);
    b->setFocusPolicy(Qt::NoFocus);
    context_group->addButton(b, i);
    connect(b, &QToolButton::clicked, this, [this, i]() {ribbon_->setCurrentIndex(i);});
    bar->addWidget(b);
    contexts_.push_back(b);
  }
  contexts_[0]->setChecked(true);

  // The rule goes AFTER the buttons are created: it needs to know which they
  // are to leave the gap for the current one.
  auto * line = new PageRule(contexts_, strip);
  strip_col->addWidget(line);
  for (auto * b : contexts_) {
    connect(b, &QToolButton::toggled, line,
      [line](bool) {line->update();});
  }

  // ----------------------------------------------------------- Utilities
  // What does something in the system without driving the arm: the Gazebo
  // window and the pad. Not "Tools": that is the tab of the gripper. A QMenu hides its tooltips unless told otherwise, and each
  // entry's says what switching it does.
  m_extras_ = new QMenu(this);
  m_extras_->setToolTipsVisible(true);
  b_extras_ = attachMenu(m_extras_);
  a_gazebo_ = m_extras_->addAction(QString());
  connect(a_gazebo_, &QAction::triggered, this, &Window::openGazebo);
  // The world back as its file says, the simulator running on.
  a_reset_world_ = m_extras_->addAction(QString());
  connect(a_reset_world_, &QAction::triggered, this,
    [this]() {bridge_->request(QStringLiteral("reset_world"));});
  // Both belong to the simulator: grey until /link_state says SIM CONNECTED
  // (updateSimActions). link_manager still refuses reset_world with the arm
  // moving, and says why in the log.
  updateSimActions();
  // The pad, switched on and off while the rest runs. Its mark follows
  // gamepad_driver's heartbeat (onNodes), not the click: a pad asked for
  // and not started must not look on. Without the script it is not offered
  // at all, rather than offered disabled: there is nothing to explain.
  a_pad_ = m_extras_->addAction(QString());
  a_pad_->setCheckable(true);
  a_pad_->setVisible(!bridge_->padCommand().isEmpty());
  connect(a_pad_, &QAction::triggered, this, &Window::togglePad);

  // ---------------------------------------------------------------- Help
  // WHAT EXPLAINS, never what acts: the documentation, the keys and
  // commands, and which version this is. The documentation is the
  // published one, opened in the browser.
  m_help_ = new QMenu(this);
  m_help_->setToolTipsVisible(true);
  b_help_ = attachMenu(m_help_);
  const bool docs = !bridge_->docsUrl().isEmpty();
  a_guide_ = m_help_->addAction(QString());
  a_guide_->setVisible(docs);
  connect(a_guide_, &QAction::triggered, this, [this]() {
      openUrl(bridge_->docsUrl() + QStringLiteral("/projects/barc/README.md"));
    });
  a_terminal_ = m_help_->addAction(QString());
  a_terminal_->setVisible(docs);
  connect(a_terminal_, &QAction::triggered, this, [this]() {
      openUrl(bridge_->docsUrl() + QStringLiteral("/projects/barc/scripts/TERMINAL.md"));
    });
  a_pad_map_ = m_help_->addAction(QString());
  a_pad_map_->setCheckable(true);
  connect(a_pad_map_, &QAction::triggered, this, &Window::showPadMap);
  a_shortcuts_ = m_help_->addAction(QString());
  connect(a_shortcuts_, &QAction::triggered, this, &Window::showShortcuts);
  m_help_->addSeparator();
  a_about_ = new QAction(this);
  connect(a_about_, &QAction::triggered, this, &Window::showAbout);
  m_help_->addAction(a_about_);
}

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
  // One driver by hand: warned first, sent only on an explicit yes, and not
  // through the door (input_router has no action for it).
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
  // working; and Tool, a placeholder today, will come in at the width it
  // needs without touching anything here.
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

// ------------------------------------------------------------------ data
void Window::onState(barc_interfaces::msg::SystemState::ConstSharedPtr state)
{
  last_state_ = *state;
  const bool first = !has_state_;
  has_state_ = true;
  if (first) {
    updateSimActions();   // the system answers again: the port decides
  }
  mode_->refresh(last_state_);
  link_->refresh(last_state_);
  joints_->refreshState(last_state_);
  drivers_->refreshState(last_state_);
  control_mode_->refreshState(last_state_);
  // The work zero is set by the system, not by this window. Here it is only
  // kept so it can be subtracted when the motion menu asks for relative.
  motion_->refresh(last_state_);
  routines_->refresh(last_state_);
  tool_->refresh(last_state_);
  teach_mini_->refresh(last_state_);
  // The state carries the RAISED alarm, which may not be in /active_alarms.
  refreshAlarms();

  if (last_state_.estop_latched != estop_latched_) {
    const bool rearmed = estop_latched_ && !last_state_.estop_latched;
    estop_latched_ = last_state_.estop_latched;
    retranslate();
    // A STOP HOLDS THE TEACHING SESSION, and rearming does not put it back by
    // itself: what was being taught may be why the stop was pressed. So once
    // rearmed it is asked -- go on with the draft, or discard it.
    if (rearmed && teach_ && teach_->active) {
      askDraft(T("teach_rearmed_text"));
    }
  }
  // The button down and up again changes the look with the latch unchanged.
  paintEstop();
  updateStatusBar();
}

void Window::onEvent(barc_interfaces::msg::EventLog::ConstSharedPtr event)
{
  log_->addEvent(*event);
}

void Window::onConnectionChanged(bool connected)
{
  if (!connected) {
    has_state_ = false;
    mode_->markDisconnected();
    link_->markDisconnected();
    joints_->markDisconnected();
    drivers_->markDisconnected();
    control_mode_->markDisconnected();
    updateSimActions();
    updateStatusBar();
    return;
  }
  // /system_state is back -- the layer restarted, or DDS hit a bump.
  // /link_state is not republished on a steady CONNECTED, so no new one will
  // come to repaint the panel and the view: they are repainted with the last.
  // With none yet there is nothing to repaint, and nothing is made up.
  if (has_port_) {
    link_->refreshPort(port_);
    view_->onPort(port_);
  }
  updateSimActions();
}

void Window::updateSimActions()
{
  // Only with the simulator connected: with USB, WiFi, no port, a port still
  // connecting or lost, or the system not answering, there is no Gazebo to
  // open a window on or to put a world back in. The Gazebo window also needs
  // the installation to say how to open it: nothing is guessed, as with
  // shutdown and restart.
  const bool sim = has_state_ && has_port_ && port_.port == PortState::SIM &&
    port_.phase == PortState::CONNECTED;
  a_gazebo_->setEnabled(sim && !bridge_->gazeboCommand().isEmpty());
  a_reset_world_->setEnabled(sim);
}

void Window::onPort(barc_gui::PortState port)
{
  port_ = port;
  has_port_ = true;
  updateSimActions();
  link_->refreshPort(port);
  joints_->refreshPort(port);
  drivers_->refreshPort(port);
  control_mode_->refreshPort(port);
  // The title follows the port: BARC Sim with the simulator, BARC with the rest.
  if (port.port != current_port_) {
    current_port_ = port.port;
    retranslate();
  }
}

void Window::onAlarms(barc_interfaces::msg::ActiveAlarms::ConstSharedPtr alarms)
{
  conditions_ = alarms->alarms;
  refreshAlarms();
}

void Window::refreshAlarms()
{
  // What needs attention is TWO different things, and both are needed.
  // /active_alarms says which conditions are seen at this instant;
  // SystemState says which one is RAISED. When a condition goes away -- the
  // missing node is relaunched -- the list empties but the alarm stays up
  // waiting for a clear_alarm, because this system does not take a fault as
  // seen just because it stopped happening.
  //
  // Feeding the box from the list alone would make it say "no alarms" with an
  // alarm raised and the arm waiting for someone to clear it.
  using E = barc_interfaces::msg::SystemState;
  std::vector<barc_interfaces::msg::Alarm> present = conditions_;
  if (has_state_ && last_state_.alarm_cause != E::ALARM_NONE) {
    bool repeated = false;
    for (const auto & a : present) {
      if (a.cause == last_state_.alarm_cause) {
        repeated = true;
      }
    }
    if (!repeated) {
      barc_interfaces::msg::Alarm raised;
      raised.cause = last_state_.alarm_cause;
      raised.severity = last_state_.alarm_severity;
      raised.detail = last_state_.alarm_detail;
      raised.action = last_state_.alarm_action;
      present.push_back(raised);
    }
  }
  active_ = present;
  alarms_->refresh(present);
  // If it is already open, it refreshes itself: an open bubble that does not
  // notice the alarm changed is worse than not having it.
  if (dialog_->isVisible()) {
    dialog_->present(present);
  }
}

void Window::showAlarms()
{
  dialog_->present(active_);
  dialog_->show();
  dialog_->raise();
}

void Window::showBlockingAlarm()
{
  // From the banner: only the one that is blocking motion. The others, if
  // any, are in their box. Putting them all here would mix up "why does it
  // not move" with "what else is going on".
  using E = barc_interfaces::msg::SystemState;
  std::vector<barc_interfaces::msg::Alarm> blocking;
  for (const auto & a : active_) {
    if (a.severity != E::SEVERITY_NOTICE) {
      blocking.push_back(a);
    }
  }
  dialog_->present(blocking.empty() ? active_ : blocking);
  dialog_->show();
  dialog_->raise();
}

void Window::onJoints(barc_gui::JointReadings joints)
{
  joints_->refresh(joints);
  motion_->setJoints(joints);
}

void Window::onTcp(barc_gui::TcpReading tcp)
{
  tcp_ = tcp;
  refreshPosition();
}

void Window::refreshPosition()
{
  // Computed once and painted in both places. The panel and the corner have
  // to say the same; computing it twice is how they end up saying different
  // things.
  // The corner shows WPos, the system the operator works in.
  const QString where = position_->present(tcp_);
  if (!tcp_.valid || !tcp_.wpos_valid) {
    corner_->setText(QStringLiteral("|  ") + where);
  } else {
    // The orientation follows the position: where the tip is says little
    // without how it is turned. Angles in the window's unit, like every other
    // angle on screen, and seven characters wide in both units ("-180.00",
    // " -3.142"), so the line keeps its length when the unit or a sign changes
    // and the numbers do not jump sideways under the eye.
    // A bar in front of every value, the position's included, and in front
    // of the fps beside it: with twelve figures on one line, spaces alone let
    // a value run into the next label.
    QString line = where;
    line.replace(QRegularExpression(QStringLiteral("\\s{2,}(?=[A-Za-z])")),
      QStringLiteral("  |  "));
    const int dec = units().decimals();
    corner_->setText(QStringLiteral("|  %1  |  R %2  |  P %3  |  Y %4")
      .arg(line)
      .arg(units().present(tcp_.wpos.rx), 7, 'f', dec)
      .arg(units().present(tcp_.wpos.ry), 7, 'f', dec)
      .arg(units().present(tcp_.wpos.rz), 7, 'f', dec));
  }
  motion_->setTcp(tcp_);
}

void Window::onNodes(barc_gui::NodeReadings nodes)
{
  nodes_->refresh(nodes);
  link_->setAge(bridge_->secondsSinceState());
  // The pad's mark says what the system says: on while gamepad_driver beats.
  pad_on_ = false;
  for (const auto & n : nodes) {
    if (n.name == QLatin1String("gamepad_driver")) {
      pad_on_ = n.alive;
      break;
    }
  }
  a_pad_->setChecked(pad_on_);
  followRestart(nodes);
}

void Window::onFpsChanged(double fps)
{
  fps_->setText(QStringLiteral("|  ") + T("view_fps").arg(fps, 0, 'f', 0));
}

void Window::openGazebo()
{
  // Launched detached and not waited for: it is a simulator window, not an
  // order to the arm. Closing it later does not stop the simulation -- the
  // server keeps publishing /joint_states, which is all the watchdog looks at
  // -- so it can be opened and closed as many times as needed.
  log_->addOwn(0, QStringLiteral("extras_gazebo_launched"),
    QString(), QString());
  launchDetached(bridge_->gazeboCommand());
}

void Window::togglePad()
{
  // The other way from what the heartbeat says, not from the mark Qt has
  // just flipped: the mark goes back to the heartbeat at once and moves when
  // gamepad_driver starts or stops beating. The script announces a stop to
  // the watchdog before killing, so switching it off raises no alarm.
  const bool on = !pad_on_;
  a_pad_->setChecked(pad_on_);
  log_->addOwn(0, QString::fromLatin1(on ? "extras_pad_on" : "extras_pad_off"),
    QString(), QString());
  launchDetached(QStringLiteral("\"%1\" %2")
    .arg(bridge_->padCommand(), on ? QStringLiteral("start") : QStringLiteral("stop")));
}

void Window::onTranslationsReady()
{
  // Only what paints foreign text. Repainting the whole window would work the
  // same and would steal the focus from the command line every time the
  // system said something new.
  routines_->repaintForeign();
  tool_->repaintForeign();
  if (has_state_) {
    mode_->refresh(last_state_);
  }
  if (dialog_->isVisible()) {
    dialog_->present(active_);
  }
  log_->retranslate();
  // The link and node panels also show link_manager's and the heartbeats'
  // own words; both repaint without rebuilding their lists.
  link_->redrawForeign();
  nodes_->retranslate();
}

void Window::onOwnLine(int level, QString key, QString a1, QString a2)
{
  log_->addOwn(level, key, a1, a2);
}

// ----------------------------------------------------------- translation
void Window::changeLanguage(Language language)
{
  if (!t().change(language)) {
    return;
  }
  // The bridge has to know BEFORE repainting: its cache is keyed by (text,
  // language), so the first pass requests whatever it lacks in the new
  // language and the second -- the one translationsReady triggers -- finds it.
  bridge_->setLanguage(language);
  retranslate();
}

void Window::retranslate()
{
  // Against the simulator the program is called BARC Sim. It is not written
  // here: the port published on /link_state says so, because this same
  // program runs against the real arm and the port is chosen while running.
  const char * title_key =
    (current_port_ == PortState::SIM) ? "title_sim" : "title";
  setWindowTitle(T(title_key));

  m_file_->setTitle(T("menu_file"));
  b_file_->setText(T("menu_file"));
  a_routines_folder_->setText(T("file_routines_folder"));
  a_worlds_folder_->setText(T("file_worlds_folder"));
  a_logs_folder_->setText(T("file_logs_folder"));
  a_logs_folder_->setToolTip(bridge_->logFolder());
  a_guide_->setText(T("help_guide"));
  a_terminal_->setText(T("help_terminal"));
  a_shortcuts_->setText(T("help_shortcuts"));
  a_pad_map_->setText(T("help_pad_map"));
  if (pad_map_ != nullptr) {
    pad_map_->retranslate();
  }
  if (teach_mini_ != nullptr) {
    teach_mini_->retranslate();
  }
  m_language_->setTitle(T("menu_language"));
  a_quit_->setText(T("menu_quit"));
  m_extras_->setTitle(T("menu_extras"));
  b_extras_->setText(T("menu_extras"));
  a_gazebo_->setText(T("extras_gazebo"));
  a_gazebo_->setToolTip(T("extras_gazebo_help"));
  a_reset_world_->setText(T("extras_reset_world"));
  a_reset_world_->setToolTip(T("extras_reset_world_help"));
  a_pad_->setText(T("extras_pad"));
  a_pad_->setToolTip(T("extras_pad_help"));
  m_help_->setTitle(T("menu_help"));
  b_help_->setText(T("menu_help"));
  a_about_->setText(T("menu_about"));
  a_language_[static_cast<std::size_t>(t().language())]->setChecked(true);

  static const char * kContexts[] = {
    "tab_status", "tab_motion", "tab_routines", "tab_tool"};
  for (std::size_t i = 0; i < contexts_.size(); ++i) {
    contexts_[i]->setText(T(kContexts[i]));
    ribbon_->setTabText(static_cast<int>(i), T(kContexts[i]));
  }
  motion_->retranslate();
  routines_->retranslate();
  tool_->retranslate();
  b_home_->setText(T("button_home"));
  b_home_->setToolTip(T("home_help"));
  b_zero_->setText(T("button_zero"));
  b_zero_->setToolTip(T("zero_help"));
  for (auto * b : b_zero_axis_) {
    b->setToolTip(T("zero_axis_help"));
  }
  zero_rot_->setText(T("zero_rot"));
  zero_rot_->setToolTip(T("zero_rot_help"));

  paintEstop(true);

  command_->setPlaceholderText(T("cmd_hint"));
  command_->setToolTip(T("cmd_help"));
  view_->retranslate();
  position_->retranslate();

  advanced_->setText(T("advanced"));

  mode_->retranslate();
  alarms_->retranslate();
  dialog_->retranslate();
  link_->retranslate();
  joints_->retranslate();
  drivers_->retranslate();
  control_mode_->retranslate();
  nodes_->retranslate();
  log_->retranslate();
  refreshPosition();
  updateStatusBar();
}

void Window::paintEstop(bool force)
{
  // The same colours as the drives strip (LinkPanel::drawDrives), so that a
  // REARM reads as an action and not as a sign: red, the stop; orange, a
  // rearm that can be done now; dark red, latched with the physical button
  // down or a blocking alarm, when pressing it would only be refused.
  static const QString kRed = QStringLiteral(
    "QPushButton { background: #a4161a; color: white; font-size: 14pt;"
    " font-weight: bold; border: none; border-radius: 4px; }"
    "QPushButton:hover { background: #c1272d; }");
  static const QString kOrange = QStringLiteral(
    "QPushButton { background: #c2570c; color: white; font-size: 14pt;"
    " font-weight: bold; border: none; border-radius: 4px; }"
    "QPushButton:hover { background: #dd6b17; }");
  static const QString kDark = QStringLiteral(
    "QPushButton { background: #6a040f; color: white; font-size: 14pt;"
    " font-weight: bold; border: none; border-radius: 4px; }");
  int look = 0;
  if (estop_latched_) {
    // The same question as the drives strip (stopReleasable). Pressed now,
    // it RELEASES the stop and nothing more: the arm stays disarmed, and
    // arming it again is the strip's Rearmar (the owner, 2026-12-07).
    const bool rearmable = has_state_ && barc_gui::stopReleasable(last_state_);
    look = rearmable ? 1 : 2;
  }
  if (look == estop_look_ && !force) {
    return;
  }
  estop_look_ = look;
  estop_->setText(estop_latched_ ? T("release_stop") : T("estop_button"));
  estop_->setStyleSheet(look == 0 ? kRed : (look == 1 ? kOrange : kDark));
}

void Window::updateStatusBar()
{
  if (!has_state_) {
    statusBar()->showMessage(bridge_->everConnected() ? T("no_state") : T("waiting"));
    return;
  }
  statusBar()->clearMessage();
}

// -------------------------------------------------------------- commands
void Window::estopPressed()
{
  // One single command for both things: input_router looks at the state and
  // decides whether this is a stop or a rearm. Deciding it here would be a
  // second opinion on something already decided elsewhere.
  bridge_->request(QStringLiteral("estop"));
}

bool Window::localCommand(const QString & text)
{
  // The slash belongs to the window. It is checked BEFORE sending anything, so
  // a mistyped /whatever does not end up asking the arm for an order that does
  // not exist.
  if (!text.startsWith(QLatin1Char('/'))) {
    return false;
  }
  const QString command_name = text.mid(1).trimmed().toLower();
  if (command_name == QLatin1String("clear")) {
    log_->wipe();
    return true;
  }
  // The session points are deleted from here and not with a button. Deleting
  // is rare -- it is done when all ten are used -- and a button next to the
  // list gets pressed by mistake precisely when the intent was to pick one.
  // The slash asks for the number to be typed, which is a deliberate step.
  if (command_name.startsWith(QLatin1String("clear_point_"))) {
    const QString which = command_name.mid(12);
    if (which == QLatin1String("all")) {
      motion_->deletePoint(0);
      return true;
    }
    bool ok = false;
    const int n = which.toInt(&ok);
    if (ok) {
      motion_->deletePoint(n);
      return true;
    }
  }
  // What `barc_cmd.sh` does from a terminal, for the terminal of this window:
  // the state in one look, closing the window alone, and the pad.
  if (command_name == QLatin1String("status")) {
    printStatus();
    return true;
  }
  // The help of this console: its own commands and the door's, from the one
  // catalogue every console reads. barc_cmd.sh's own (`status`, `gui`) are
  // not listed: they are answered there, not here.
  if (command_name == QLatin1String("help") || command_name.startsWith(QLatin1String("help "))) {
    printHelp(command_name.mid(4).trimmed());
    return true;
  }
  if (command_name == QLatin1String("gui_off")) {
    // The window alone. Closing it from its X stops the whole system; this
    // is the way to leave the system up, as `barc_cmd.sh gui off` is from a
    // terminal.
    alone_ = true;
    close();
    return true;
  }
  if (command_name == QLatin1String("pad") || command_name.startsWith(QLatin1String("pad "))) {
    const QString arg = command_name.mid(3).trimmed();
    if (bridge_->padCommand().isEmpty()) {
      log_->addOwn(1, QStringLiteral("cmd_pad_not_offered"), QString(), QString());
    } else if (arg.isEmpty()) {
      log_->addOwn(0, QStringLiteral("cmd_status_pad"),
        T(pad_on_ ? "status_on" : "status_off"), QString());
    } else if ((arg == QLatin1String("on")) != pad_on_ &&
      (arg == QLatin1String("on") || arg == QLatin1String("off")))
    {
      togglePad();
    } else if (arg == QLatin1String("on") || arg == QLatin1String("off")) {
      log_->addOwn(0, QStringLiteral("cmd_status_pad"),
        T(pad_on_ ? "status_on" : "status_off"), QString());
    } else {
      log_->addOwn(1, QStringLiteral("cmd_local_unknown"), text, QString());
    }
    return true;
  }
  log_->addOwn(1, QStringLiteral("cmd_local_unknown"), text, QString());
  return true;
}

void Window::printStatus()
{
  if (has_state_) {
    log_->addOwn(0, QStringLiteral("cmd_status_mode"), modeWord(last_state_.mode),
      bridge_->text(QString::fromStdString(last_state_.status_message)));
  } else {
    log_->addOwn(1, QStringLiteral("cmd_status_mode"), T("no_system"), QString());
  }
  // The port by the words of the link panel, and its phase.
  static const char * kPort[] = {"port_sim", "port_usb", "port_wifi"};
  static const char * kPhase[] = {"status_phase_none", "status_phase_connecting",
    "status_phase_connected", "status_phase_lost", "status_phase_closing",
    "status_phase_failed"};
  const int port = PortState::index(port_.port);
  if (!has_port_ || port < 0) {
    log_->addOwn(0, QStringLiteral("cmd_status_no_port"), QString(), QString());
  } else {
    log_->addOwn(0, QStringLiteral("cmd_status_port"), T(kPort[port]),
      T(port_.phase <= PortState::FAILED ? kPhase[port_.phase] : "no_data"));
  }
  const QString routine = routines_->runningSummary();
  if (routine.isEmpty()) {
    log_->addOwn(0, QStringLiteral("cmd_status_no_routine"), QString(), QString());
  } else {
    log_->addOwn(0, QStringLiteral("cmd_status_routine"), routine, QString());
  }
  if (!bridge_->padCommand().isEmpty()) {
    log_->addOwn(0, QStringLiteral("cmd_status_pad"),
      T(pad_on_ ? "status_on" : "status_off"), QString());
  }
}

void Window::printHelp(const QString & what)
{
  const CommandCatalog & catalog = commands();
  if (!catalog.ok()) {
    log_->addOwn(2, QStringLiteral("cmd_help_unreadable"), catalog.error(), QString());
    return;
  }
  // Every answer is a list read downwards, one item per line, and only what
  // was asked for. Each line keeps ids ("door:tool", a topic id), not text:
  // the log resolves them when painting, so a language switch repaints them.
  const QStringList sections = {QStringLiteral("gui"), QStringLiteral("door")};
  const QString topic = CommandCatalog::fold(what);
  if (what.isEmpty()) {
    log_->addOwn(0, QStringLiteral("cmd_help_header"), QString(), QString());
    for (const auto & id : catalog.topics(sections)) {
      log_->addOwn(0, QStringLiteral("cmd_help_topic"), id,
        QString::number(catalog.inTopic(sections, id).size()));
    }
    log_->addOwn(0, QStringLiteral("cmd_help_topic_console"), QString(), QString());
    return;
  }
  if (topic == QLatin1String("console")) {
    log_->addOwn(0, QStringLiteral("cmd_help_console"), QString(), QString());
    return;
  }
  if (catalog.topics(sections).contains(topic)) {
    log_->addOwn(0, QStringLiteral("cmd_help_group"), topic, QString());
    for (const auto & hit : catalog.inTopic(sections, topic)) {
      log_->addOwn(0, QStringLiteral("cmd_help_line"), hit.second->usage,
        hit.first + QLatin1Char(':') + hit.second->name);
    }
    return;
  }
  const auto hits = catalog.find(sections, what);
  if (!hits.empty()) {
    for (const auto & hit : hits) {
      const CommandEntry & e = *hit.second;
      log_->addOwn(0, QStringLiteral("cmd_help_usage"), e.usage, e.group);
      log_->addOwn(0, QStringLiteral("cmd_help_summary"),
        hit.first + QLatin1Char(':') + e.name, QString());
      if (!e.example.isEmpty()) {
        log_->addOwn(0, QStringLiteral("cmd_help_example"), e.example, QString());
      }
    }
    return;
  }
  // Not a topic nor a command: a search, by name, keyword and summary.
  const auto found = catalog.search(sections, what);
  if (found.empty()) {
    log_->addOwn(1, QStringLiteral("cmd_help_unknown"), what, QString());
    return;
  }
  log_->addOwn(0, QStringLiteral("cmd_help_found"), what, QString());
  for (const auto & hit : found) {
    const QString typed = (hit.first == QLatin1String("gui") ? QStringLiteral("/") : QString()) +
      hit.second->name;
    log_->addOwn(0, QStringLiteral("cmd_help_line"), typed,
      hit.first + QLatin1Char(':') + hit.second->name);
  }
}

void Window::sendCommand()
{
  const QString text = command_->text().trimmed();
  if (text.isEmpty()) {
    return;
  }
  command_->history_.append(text);
  while (command_->history_.size() > 100) {
    command_->history_.removeFirst();
  }
  // The box is emptied because the text went out, which is all this window
  // knows. If it is accepted it will show in the state; if rejected, in the
  // event log.
  command_->clear();
  if (localCommand(text)) {
    return;
  }
  const int cut = text.indexOf(QLatin1Char(' '));
  const QString action = (cut < 0) ? text : text.left(cut);
  const QString argument = (cut < 0) ? QString() : text.mid(cut + 1).trimmed();
  bridge_->request(action, argument);
}

void Window::launchDetached(const QString & command)
{
  // Starts something that is going to kill whoever started it: without
  // detaching it, the script that comes to shut the system down dies halfway
  // when its parent dies, which is the first thing the script does.
  QProcess::startDetached(QStringLiteral("bash"), {QStringLiteral("-lc"), command});
}

void Window::restartLayer()
{
  const QString cmd = bridge_->restartCommand();
  if (cmd.isEmpty()) {
    return;
  }
  QMessageBox notice(this);
  notice.setWindowTitle(T("restart_title"));
  notice.setText(T("restart_text").arg(cmd));
  notice.setIcon(QMessageBox::Question);
  auto * yes = notice.addButton(T("button_yes"), QMessageBox::YesRole);
  notice.addButton(T("button_no"), QMessageBox::NoRole);
  notice.exec();
  if (notice.clickedButton() != yes) {
    return;
  }
  launchDetached(cmd);
  // Whom to wait for is decided NOW, by looking at who is alive, and not with
  // a list written here: the restart script may change who goes down, and a
  // copied list goes stale silently.
  beginRestart(nodes_->latest());
}

void Window::beginRestart(const NodeReadings & before)
{
  expected_.clear();
  for (const auto & n : before) {
    if (n.alive) {
      expected_ << n.name;
    }
  }
  restart_began_ = false;
  restart_since_ = QDateTime::currentMSecsSinceEpoch();

  if (dlg_restart_ == nullptr) {
    dlg_restart_ = new QDialog(this);
    // Not modal, for the same reason as the alarm bubble: a modal dialog eats
    // the first click, and the estop has to stay a single click while
    // waiting.
    dlg_restart_->setWindowFlags(Qt::Tool | Qt::WindowTitleHint);
    dlg_restart_->setModal(false);
    dlg_restart_->resize(340, 260);
    auto * col = new QVBoxLayout(dlg_restart_);
    lbl_restart_ = new QLabel();
    lbl_restart_->setWordWrap(true);
    col->addWidget(lbl_restart_);
    restart_list_ = new QLabel();
    restart_list_->setFont(mono(9));
    restart_list_->setTextFormat(Qt::RichText);
    restart_list_->setAlignment(Qt::AlignTop);
    col->addWidget(restart_list_, 1);
  }
  dlg_restart_->setWindowTitle(T("restart_progress_title"));
  lbl_restart_->setText(T("restart_progress_text"));
  restart_list_->setText(QString());
  dlg_restart_->show();
  dlg_restart_->raise();
  followRestart(nodes_->latest());
}

void Window::followRestart(const NodeReadings & now)
{
  if (dlg_restart_ == nullptr || !dlg_restart_->isVisible()) {
    return;
  }
  int running = 0;
  QStringList lines;
  for (const QString & name : expected_) {
    bool alive = false;
    for (const auto & n : now) {
      if (n.name == name) {
        alive = n.alive;
        break;
      }
    }
    if (alive) {
      ++running;
    } else {
      restart_began_ = true;   // somebody has been seen going down
    }
    lines << QStringLiteral("%1 <span style='color:%2'>%3</span>")
      .arg(name.toHtmlEscaped(),
      alive ? QStringLiteral("#2d6a4f") : QStringLiteral("#a06000"),
      alive ? T("restart_node_ok") : T("restart_node_waiting"));
  }

  QString header = T("restart_count")
    .arg(running).arg(expected_.size());
  const qint64 elapsed_ms = QDateTime::currentMSecsSinceEpoch() - restart_since_;
  if (elapsed_ms > 90000 && running < expected_.size()) {
    header += QStringLiteral("\n") + T("restart_slow");
  }
  lbl_restart_->setText(T("restart_progress_text") + QStringLiteral("\n\n") + header);
  restart_list_->setText(lines.join(QStringLiteral("<br>")));

  // Close only when they are ALL back and somebody was also seen going down.
  // Without that second condition the window closes on the first heartbeat,
  // before the kill order arrives, and the operator sees a flicker instead of
  // a wait.
  if (restart_began_ && running == expected_.size() && !expected_.isEmpty()) {
    log_->addOwn(0, QStringLiteral("restart_done"),
      QString(), QString());
    dlg_restart_->hide();
  }
}

void Window::showAbout()
{
  // By hand and not QMessageBox::about: the buttons Qt adds come out in
  // English whatever happens, because their catalogue is a .qm that is not
  // installed here.
  QMessageBox about(this);
  about.setWindowTitle(T("about_title"));
  about.setTextFormat(Qt::RichText);
  // The version it is, and that it is a beta: what whoever reports a
  // problem has to say first.
  const QString ros = QString::fromLocal8Bit(qgetenv("ROS_DISTRO"));
  // And where the project lives: a link that opens in the browser.
  const QString repo = bridge_->repoUrl().toHtmlEscaped();
  about.setText(T("about_text") + QStringLiteral("<br><br>") + T("about_version")
    .arg(bridge_->version().isEmpty() ? T("about_unknown") : bridge_->version().toHtmlEscaped(),
    ros.isEmpty() ? T("about_unknown") : ros.toHtmlEscaped()) +
    QStringLiteral("<br>") + T("about_repo")
    .arg(QStringLiteral("<a href=\"%1\">%1</a>").arg(repo)));
  about.setTextInteractionFlags(Qt::TextBrowserInteraction);
  about.addButton(T("button_close"), QMessageBox::AcceptRole);
  about.exec();
}

void Window::showShortcuts()
{
  QMessageBox keys(this);
  keys.setWindowTitle(T("shortcuts_title"));
  keys.setTextFormat(Qt::RichText);
  keys.setText(T("shortcuts_text"));
  keys.addButton(T("button_close"), QMessageBox::AcceptRole);
  keys.exec();
}

void Window::onTeach(barc_interfaces::msg::TeachState::ConstSharedPtr teach)
{
  teach_ = teach;
  const bool active = teach->active;
  const int steps = static_cast<int>(teach->steps.size());
  mode_->setRecording(active, steps);
  motion_->setRecording(active, steps);
  routines_->setRecording(active, steps);
  placeTeachMini();
  // A DRAFT LEFT BEHIND: a session that was not finished -- the window
  // closed keeping it, the nodes stopped under it. Said once, when this
  // window learns of it.
  if (teach->pending && !active && !pending_asked_) {
    pending_asked_ = true;
    askDraft(T("teach_pending_text"));
  }
}

void Window::goTeach()
{
  ribbon_->setCurrentWidget(routines_);
  routines_->showTeach();
}

void Window::placeTeachMini()
{
  const bool page_shown = ribbon_->currentWidget() == routines_ && routines_->teachShown();
  teach_mini_->setWanted(!page_shown);
}

void Window::askDraft(const QString & text)
{
  // Through the event loop, never from inside the callback that noticed: a
  // modal dialog opened there would run a second loop under the signal that
  // is still being delivered.
  if (asking_draft_) {
    return;
  }
  asking_draft_ = true;
  QTimer::singleShot(0, this, [this, text]() {
      QMessageBox box(this);
      box.setWindowTitle(T("teach_pending_title"));
      box.setIcon(QMessageBox::Question);
      box.setText(text);
      auto * go_on = box.addButton(T("teach_resume"), QMessageBox::AcceptRole);
      auto * discard = box.addButton(T("teach_discard"), QMessageBox::DestructiveRole);
      box.addButton(T("teach_later"), QMessageBox::RejectRole);
      box.setDefaultButton(qobject_cast<QPushButton *>(go_on));
      box.exec();
      asking_draft_ = false;
      if (box.clickedButton() == go_on) {
        bridge_->request(QStringLiteral("teach_resume"));
        goTeach();
      } else if (box.clickedButton() == discard) {
        bridge_->request(QStringLiteral("teach_discard"));
      }
    });
}

void Window::showPadMap()
{
  // A box in the top right corner of the 3D view, on or off from the menu.
  if (a_pad_map_->isChecked()) {
    // OPENING THE MAP SWITCHES THE PAD ON, if it is off: a map of a pad that
    // is not running has nothing to show, and whoever opens it is about to
    // use the pad. Closing the map does NOT switch it off: the map is a
    // help, and the pad is switched off where it is switched on, in
    // Utilities.
    if (!pad_on_ && !bridge_->padCommand().isEmpty()) {
      log_->addOwn(0, QStringLiteral("extras_pad_on"), QString(), QString());
      launchDetached(QStringLiteral("\"%1\" start").arg(bridge_->padCommand()));
    }
    pad_map_->show();
    pad_map_->raise();
  } else {
    pad_map_->hide();
  }
}

void Window::openPath(const QString & path)
{
  if (!QDesktopServices::openUrl(QUrl::fromLocalFile(path))) {
    log_->addOwn(1, QStringLiteral("file_open_failed"), path, QString());
  }
}

void Window::openUrl(const QString & url)
{
  if (!QDesktopServices::openUrl(QUrl(url))) {
    log_->addOwn(1, QStringLiteral("file_open_failed"), url, QString());
  }
}

// ---------------------------------------------------------------- closing
void Window::startView()
{
  view_->start();
}

void Window::releaseResources()
{
  // Hangs from `aboutToQuit` so it also holds when leaving through
  // `app.quit()`, which does not go through closeEvent. Releasing RViz here
  // and not in the destructor is what keeps the process from dying ON close:
  // when Qt starts destroying widgets, the paint loop is still spinning.
  view_->release();
}

void Window::closeEvent(QCloseEvent * event)
{
  const QString stop_cmd = bridge_->stopCommand();
  if (alone_ || stop_cmd.isEmpty()) {
    // The installation has not said how to shut down. The window closes and
    // that is all: guessing how to bring a system down is worse than not
    // offering it.
    releaseResources();
    event->accept();
    return;
  }

  // CLOSING THE WINDOW CLOSES BARC. Running without the interface is its own
  // way of starting the system, from a terminal (barc_headless.sh), and that
  // is also where the interface alone is closed with the system left up
  // (barc_cmd.sh gui off). So the window asks one thing only: whether to
  // stop everything, with Cancel as the default, since stopping mid-motion
  // leaves the arm wherever it is.
  QMessageBox notice(this);
  notice.setWindowTitle(T("quit_title"));
  notice.setIcon(QMessageBox::Question);
  QString text = T("quit_question");
  using E = barc_interfaces::msg::SystemState;
  if (has_state_ &&
    (last_state_.mode == E::MODE_JOG || last_state_.mode == E::MODE_MOVE ||
    last_state_.mode == E::MODE_AUTO))
  {
    text += QStringLiteral("\n\n") + T("quit_moving");
  }
  // A TEACHING SESSION OPEN is asked about here, in the same question: the
  // draft is kept by default -- the next start offers to go on with it --
  // and thrown away only if the box is ticked.
  const bool teaching = teach_ && (teach_->active || teach_->pending);
  QCheckBox * discard_draft = nullptr;
  if (teaching) {
    text += QStringLiteral("\n\n") + T("quit_teach");
    discard_draft = new QCheckBox(T("quit_teach_discard"));
    notice.setCheckBox(discard_draft);
  }
  notice.setText(text);
  auto * b_all = notice.addButton(T("quit_all"), QMessageBox::AcceptRole);
  auto * cancel_button = notice.addButton(T("quit_cancel"), QMessageBox::RejectRole);
  notice.setDefaultButton(qobject_cast<QPushButton *>(cancel_button));
  notice.exec();

  if (notice.clickedButton() == b_all) {
    if (discard_draft != nullptr && discard_draft->isChecked()) {
      // The request goes out through the bridge's queue, on the ROS thread,
      // and the stop that follows brings the nodes down: it is given the
      // half second it takes to get there first.
      bridge_->request(QStringLiteral("teach_discard"));
      QEventLoop wait;
      QTimer::singleShot(600, &wait, &QEventLoop::quit);
      wait.exec();
    }
    releaseResources();
    launchDetached(stop_cmd);
    event->accept();
  } else {
    event->ignore();
  }
}

}  // namespace barc_gui
