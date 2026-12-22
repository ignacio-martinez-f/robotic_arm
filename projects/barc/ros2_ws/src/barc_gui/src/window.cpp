// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Window's wiring (constructor), its top strip of menus and tab buttons, and
// its closing. The rest of the class is in window_layout.cpp,
// window_updates.cpp, window_language.cpp, window_commands.cpp,
// window_restart.cpp, window_help.cpp and window_teach.cpp.

#include "barc_gui/window.hpp"

#include "barc_gui/alarm_dialog.hpp"
#include "barc_gui/control_mode_panel.hpp"
#include "barc_gui/drivers_panel.hpp"
#include "barc_gui/fonts.hpp"
#include "barc_gui/joints_panel.hpp"
#include "barc_gui/link_panel.hpp"
#include "barc_gui/mode_panel.hpp"
#include "barc_gui/motion_tab.hpp"
#include "barc_gui/pad_map.hpp"
#include "barc_gui/teach_mini.hpp"

#include <QActionGroup>
#include <QButtonGroup>
#include <QCheckBox>
#include <QCloseEvent>
#include <QColor>
#include <QEvent>
#include <QEventLoop>
#include <QFile>
#include <QIcon>
#include <QKeySequence>
#include <QLabel>
#include <QMenuBar>
#include <QMessageBox>
#include <QPainter>
#include <QPixmap>
#include <QPushButton>
#include <QShortcut>
#include <QSplitter>
#include <QStatusBar>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include "barc_gui/texts.hpp"
#include "barc_gui/command_line.hpp"
#include "barc_gui/log_panel.hpp"

namespace barc_gui
{

namespace
{
// Height of the program icon at the left of the top strip [px].
constexpr int kMenuIconHeight = 18;

/// The edge of the page: a one-pixel rule that breaks under the current tab.
/**
 * Drawn BY HAND because a style sheet cannot produce it:
 *
 *   - `border-bottom` on the QToolBar plus a negative `margin-bottom` on the
 *     checked button does not work, because the bar ignores the negative
 *     margin and the button ends a few pixels above the rule.
 *   - one `border-bottom` per button leaves the line in pieces: it breaks in
 *     the gap between buttons and does not reach the right edge of the window,
 *     where there are no buttons.
 *
 * Painting it takes a few lines and does not depend on the desktop style.
 * `buttons` are the tab buttons of the strip; the rule is not owned by them.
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

// ---------------------------------------------------------------- wiring
// Builds the strip, the column and the 3D view, and connects every bridge
// signal to the slot that paints it.
Window::Window(Bridge * bridge)
: bridge_(bridge)
{
  // Set even though some desktops ignore it -- the taskbar keeps showing Qt's
  // generic icon -- because it is the proper way to say which icon belongs to
  // the window, and other desktops do use it.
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

  // The alarm bubble is built with the window, though it is not shown:
  // creating it on the click would make it appear late precisely when time is
  // short.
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
  // It is a QToolBar and not the menu bar, because the two ways of putting
  // the tabs in the menu bar fail:
  //
  //   1. A checkable QAction in QMenuBar. Qt's style sheet does NOT accept
  //      `:checked` on `QMenuBar::item` -- only `:selected` and `:pressed` --
  //      so the check shows while the mouse is over it and goes out on
  //      release, whatever one does with the style.
  //   2. A QToolButton inside a QWidgetAction added to QMenuBar. It takes its
  //      room and IS NOT PAINTED: the bar is left with a blank gap between
  //      File and Utilities.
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
      // The checked one has no visible bottom side: it is painted in the
      // background colour, and PageRule leaves a gap in the page edge under
      // it. That way the tab and the panel are one continuous surface and the
      // others stay behind, which is what a folder tab does.
      //
      // Painting the side in the background colour instead of leaving it
      // transparent matters: with transparent, the black rule would show
      // underneath and the continuity would break where it has to be whole.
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
  // window and the pad. Not "Tools": that is the tab of the gripper. A QMenu
  // hides its tooltips unless told otherwise, and each entry's says what
  // switching it does.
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
  // The manual opens in the interface's language: docs/es or docs/en hold the
  // same pages under the same names.
  const auto manual = [this](const QString & page) {
      const QString folder = t().language() == Language::ES ?
        QStringLiteral("/docs/es/") : QStringLiteral("/docs/en/");
      openUrl(bridge_->docsUrl() + folder + page);
    };
  connect(a_guide_, &QAction::triggered, this, [manual]() {
      manual(QStringLiteral("index.md"));
    });
  a_terminal_ = m_help_->addAction(QString());
  a_terminal_->setVisible(docs);
  connect(a_terminal_, &QAction::triggered, this, [manual]() {
      manual(QStringLiteral("barc/terminal.md"));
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

// ---------------------------------------------------------------- closing
// Builds the 3D view once the window is shown.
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
    // The window was told to close alone (/gui_off) or the installation has
    // not said how to shut down. The window closes and that is all: guessing
    // how to bring a system down is worse than not offering it.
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
