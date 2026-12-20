// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include "barc_gui/view.hpp"

#include <QDateTime>
#include <QHBoxLayout>
#include <QPainter>
#include <QResizeEvent>
#include <QVBoxLayout>
#include <QWindow>

#include <rviz_common/display.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/tool_manager.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <rviz_rendering/render_window.hpp>

#include "barc_gui/texts.hpp"

namespace barc_gui
{

namespace
{
// The wheel's side, in pixels: about the height of the label's text, so it
// reads as part of the line and not as a second element beside it.
constexpr int kWheelSide = 18;
// Room between the wheel and the text, and the label's own side padding,
// which the stylesheet below also uses.
constexpr int kWheelGap = 10;
constexpr int kLabelPadding = 14;
}  // namespace

/// A spinning arc, drawn by hand.
/**
 * Painted with QPainter and not taken from an animated image: there is no file
 * to ship or to lose, and it is drawn in the label's own colours. The timer runs only
 * while the wheel is on screen; a hidden wheel that keeps ticking wakes the
 * GUI thirty times a second for nothing.
 */
class Spinner : public QWidget
{
public:
  explicit Spinner(QWidget * parent)
  : QWidget(parent)
  {
    setFixedSize(kWheelSide, kWheelSide);
    // About 30 Hz and twelve degrees a frame, one turn a second: smooth to the
    // eye and slow enough not to look like an alarm.
    timer_.setInterval(33);
    QObject::connect(&timer_, &QTimer::timeout, this, [this]() {
        angle_ = (angle_ + 12) % 360;
        update();
      });
  }

protected:
  void showEvent(QShowEvent * event) override
  {
    QWidget::showEvent(event);
    timer_.start();
  }

  void hideEvent(QHideEvent * event) override
  {
    QWidget::hideEvent(event);
    timer_.stop();
  }

  void paintEvent(QPaintEvent *) override
  {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const qreal pen = 2.5;
    const QRectF box = QRectF(rect()).adjusted(pen, pen, -pen, -pen);
    // A faint full ring as the track, and three quarters of it bright on top:
    // the gap is what the eye follows round.
    p.setPen(QPen(QColor(0x5a, 0x5a, 0x5a), pen));
    p.drawEllipse(box);
    p.setPen(QPen(QColor(0xdd, 0xdd, 0xdd), pen, Qt::SolidLine, Qt::RoundCap));
    // Qt counts angles counter-clockwise in sixteenths of a degree; the
    // negative start makes the wheel turn clockwise.
    p.drawArc(box, -angle_ * 16, 270 * 16);
  }

private:
  QTimer timer_;
  int angle_ {0};
};

View::View(const std::string & fixed_frame, const std::string & tcp_frame,
  QWidget * parent)
: QWidget(parent), fixed_frame_(fixed_frame), tcp_frame_(tcp_frame)
{
  auto * col = new QVBoxLayout(this);
  col->setContentsMargins(0, 0, 0, 0);
  col->setSpacing(0);

  // A thin strip and nothing more. The view is for looking at the arm, and
  // every control put on it is room that stops being arm.
  auto * strip = new QWidget();
  strip->setStyleSheet(QStringLiteral("background: #2b2b2b;"));
  auto * row = new QHBoxLayout(strip);
  row->setContentsMargins(6, 3, 6, 3);
  row->setSpacing(14);

  // Off on opening. With six joints the tree hides the model, and what one
  // wants to see on opening is the arm: the tree explains why the arm is where
  // it is, which is a question asked later.
  tree_ = new QCheckBox();
  tree_->setChecked(false);
  tree_->setStyleSheet(QStringLiteral("QCheckBox { color: #bbb; }"));
  connect(tree_, &QCheckBox::toggled, this, &View::showTree);
  row->addWidget(tree_);

  // Only the tool triad, without the whole tree. It answers "where does the
  // arm go if I press +X", and for that the full tree is too much: with six
  // joints there are seven triads and only one matters.
  axes_ = new QCheckBox();
  // Off on opening, like the tree: the view opens to look at the arm, and the
  // triad is switched on when a jog direction has to be decided.
  axes_->setChecked(false);
  axes_->setStyleSheet(QStringLiteral("QCheckBox { color: #bbb; }"));
  connect(axes_, &QCheckBox::toggled, this, &View::showAxes);
  row->addWidget(axes_);

  row->addStretch(1);
  col->addWidget(strip);

  notice_ = new QLabel();
  notice_->setAlignment(Qt::AlignCenter);
  notice_->setStyleSheet(QStringLiteral("color: #777; background: #2b2b2b;"));
  col->addWidget(notice_, 1);

  // Without a connected port no /robot_description arrives and RViz paints
  // the grid alone: a viewer with no arm and no explanation looks broken. The
  // label goes ON TOP of the render, not in its place: the grid still says the
  // view works, and the label says why there is nothing to see.
  //
  // It is created here, but it is hung from the main window when the render
  // is mounted (start). RViz's render is an embedded QWindow, and Qt hangs
  // its X window directly from the main window, ABOVE the whole widget tree:
  // a label that is a child of this view would stay under the render however
  // much it were raised (measured with xwininfo). As a native child of the
  // main window, raised, it is a sibling of the render in X and stays on top.
  no_model_ = new QLabel(this);
  no_model_->setAlignment(Qt::AlignCenter);
  no_model_->setStyleSheet(labelStyle(false));
  no_model_->hide();
  // Hidden until a phase under way asks for it. It follows the label when the
  // label changes parent, as any child does.
  wheel_ = new Spinner(no_model_);
  wheel_->hide();

  retranslate();
}

void View::onPort(barc_gui::PortState port)
{
  phase_ = port.phase;
  // The model only in CONNECTED. Left on outside it, it would stay painted in
  // its last pose under a label saying there is no model. On returning to
  // CONNECTED the session is already new and resetTime() is already done: the
  // session signal arrives before this one, through the same queue.
  if (robot_) {
    robot_->setEnabled(phase_ == PortState::CONNECTED);
  }
  if (tool_) {
    tool_->setEnabled(phase_ == PortState::CONNECTED);
  }
  if (no_model_) {
    no_model_->setText(noModelText());
  }
  placeNoModel();
}

void View::onSessionStarted()
{
  // Empties RViz's TF buffer and resets the displays. Without this the model
  // comes back in the previous session's pose until the new clock catches up
  // with the old one. It does not touch the camera or the switches: those
  // belong to whoever is looking, not to the port.
  if (manager_) {
    manager_->resetTime();
  }
}

bool View::underWay() const
{
  // LINK_LOST counts: link_manager is retrying on its own, and the link comes
  // back or the phase changes without anyone pressing anything.
  return phase_ == PortState::CONNECTING || phase_ == PortState::CLOSING ||
         phase_ == PortState::LINK_LOST;
}

QString View::labelStyle(bool wheel)
{
  // With the wheel, the text moves right to leave it room on its left.
  const int left = wheel ? kLabelPadding + kWheelSide + kWheelGap : kLabelPadding;
  // Scoped to QLabel: the wheel is a child and paints itself, and an
  // unscoped rule would reach it too.
  return QStringLiteral(
    "QLabel { color: #ddd; background: #3c3c3c; border: 1px solid #5a5a5a; "
    "padding: 8px %1px 8px %2px; }").arg(kLabelPadding).arg(left);
}

QString View::noModelText() const
{
  switch (phase_) {
    case PortState::CONNECTED:
      return QString();
    case PortState::CONNECTING:
      return T("view_connecting");
    case PortState::LINK_LOST:
      return T("view_no_link");
    case PortState::CLOSING:
      return T("view_closing");
    case PortState::FAILED:
      return T("view_no_response");
    default:
      return T("view_no_model");
  }
}

void View::resizeEvent(QResizeEvent * event)
{
  QWidget::resizeEvent(event);
  placeNoModel();
}

void View::placeNoModel()
{
  // Only with the render mounted: before that, or if it could not be mounted,
  // the space is taken by the notice, which says something else.
  if (no_model_ == nullptr) {
    return;
  }
  if (!mounted_ || panel_ == nullptr || phase_ == PortState::CONNECTED) {
    no_model_->hide();
    return;
  }
  const bool wheel = underWay();
  // The stylesheet only when it changes: setting it repolishes the label, and
  // this runs on every resize.
  if (wheel != wheel_->isVisibleTo(no_model_)) {
    no_model_->setStyleSheet(labelStyle(wheel));
  }
  wheel_->setVisible(wheel);
  QWidget * primary = window();
  no_model_->adjustSize();
  // Inside the border, on the padding the stylesheet leaves on the left, and
  // centred on the text's height.
  wheel_->move(kLabelPadding + 1, (no_model_->height() - kWheelSide) / 2);
  const QRect zone(panel_->mapTo(primary, QPoint(0, 0)), panel_->size());
  no_model_->move(zone.center() - no_model_->rect().center());
  no_model_->show();
  // Its X window is raised, not the widget: QWidget::raise() does nothing if
  // the widget is already the last of its siblings in Qt, and the render is
  // not a sibling Qt counts (it is a QWindow). Only the X stacking puts it on
  // top; checked with xwininfo.
  if (QWindow * win = no_model_->windowHandle()) {
    win->raise();
  }
}

View::~View()
{
  release();
}

bool View::start()
{
  if (mounted_) {
    return true;
  }
  try {
    // A node of its own, not the GUI's. RViz wants it wrapped in its
    // RosNodeAbstraction, which builds its node and spins it in its own
    // thread; it does not accept a ready-made one. It shows up as
    // /barc_gui_view in the node list, and the name says whose it is so that
    // nobody takes it for a second client of the arm: it commands nothing, it
    // only subscribes.
    node_ = std::make_shared<rviz_common::ros_integration::RosNodeAbstraction>(
      "barc_gui_view");

    // The "no model" label moves to the main window, native, and BEFORE the
    // render is created: doing it afterwards forces Qt to rebuild the sibling
    // X windows and the render ends up under them, hidden.
    no_model_->setParent(window());
    no_model_->setAttribute(Qt::WA_NativeWindow);
    no_model_->hide();

    panel_ = new rviz_common::RenderPanel(this);
    layout()->replaceWidget(notice_, panel_);
    notice_->hide();
    panel_->show();

    // The render window needs the native window already created. That is why
    // this is not in the constructor: before the main window's show() there is
    // none yet, and what is left is a black panel that never recovers.
    panel_->getRenderWindow()->initialize();

    manager_ = new rviz_common::VisualizationManager(
      panel_, node_, nullptr, node_->get_raw_node()->get_clock());
    panel_->initialize(manager_);
    manager_->initialize();
    manager_->startUpdate();
    manager_->setFixedFrame(QString::fromStdString(fixed_frame_));

    manager_->createDisplay("rviz_default_plugins/Grid", "Grid", true);
    // Enabled only if already in CONNECTED: the view can be mounted with the
    // port already open or with none.
    robot_ = manager_->createDisplay(
      "rviz_default_plugins/RobotModel", "Robot",
      phase_ == PortState::CONNECTED);
    if (robot_) {
      robot_->subProp("Description Topic")->setValue("/robot_description");
    }
    // The tool, a model of its own beside the arm's: tool_manager publishes
    // its URDF hung from the flange and moves its joints on TF. The arm's
    // description is never rebuilt for a tool, so the simulator and the real
    // arm's robot_state_publisher stay as they are.
    tool_ = manager_->createDisplay(
      "rviz_default_plugins/RobotModel", "Tool",
      phase_ == PortState::CONNECTED);
    if (tool_) {
      tool_->subProp("Description Topic")->setValue("/tool_description");
    }
    tf_ = manager_->createDisplay(
      "rviz_default_plugins/TF", "TF", tree_->isChecked());

    // The tool triad, alone. An Axes display anchored to the TCP frame draws
    // exactly the three axes with their colours, which is what one needs to
    // see before pressing a jog button. It comes for free: RViz ships it.
    axes_display_ = manager_->createDisplay(
      "rviz_default_plugins/Axes", "TCP", axes_->isChecked());
    if (axes_display_) {
      if (auto * frame = axes_display_->subProp("Reference Frame")) {
        frame->setValue(QString::fromStdString(tcp_frame_));
      }
      // Short and thin: they are a direction reference, not one more piece of
      // the scene. Long ones would hide the tool one wants to look at.
      if (auto * long_text = axes_display_->subProp("Length")) {
        long_text->setValue(0.12);
      }
      if (auto * radius = axes_display_->subProp("Radius")) {
        radius->setValue(0.006);
      }
    }

    // WITHOUT THIS THE VIEW IS A PHOTO. In RViz the mouse is handled by the
    // active tool; without ToolManager the panel's events go nowhere and the
    // camera does not move. Only MoveCamera, for the reason in the header.
    auto * tools = manager_->getToolManager();
    auto * move_tool = tools->addTool("rviz_default_plugins/MoveCamera");
    tools->setCurrentTool(move_tool);
    tools->setDefaultTool(move_tool);

    manager_->getViewManager()->setCurrentViewControllerType(
      "rviz_default_plugins/Orbit");
    isometricCamera();

    mounted_ = true;
    showTree(tree_->isChecked());
    showAxes(axes_->isChecked());

    // Measured once per second. More often gives a number that jumps and
    // cannot be read; less often, one that arrives too late to notice a stall.
    frames_ = manager_->getFrameCount();
    measured_at_ = QDateTime::currentMSecsSinceEpoch();
    fps_timer_ = new QTimer(this);
    connect(fps_timer_, &QTimer::timeout, this, &View::measureFps);
    fps_timer_->start(1000);
    placeNoModel();
    // The render finishes mounting with the event loop running: the label is
    // placed again one second later, with everything in its place.
    QTimer::singleShot(1000, this, &View::placeNoModel);
    return true;
  } catch (const std::exception & e) {
    // The drawing is lost, not the control: the GUI works the same without the
    // 3D view, so the notice says it is missing and everything else goes on.
    notice_->setText(QStringLiteral("%1\n\n%2")
      .arg(T("view_failed"), QString::fromUtf8(e.what())));
    notice_->show();
    tree_->setEnabled(false);
    axes_->setEnabled(false);
    return false;
  }
}

void View::isometricCamera()
{
  // Seen from the front and level, the arm looks flat: the links overlap and
  // one cannot tell which is in front. From a corner and somewhat raised the
  // volume shows, which is what a 3D view is for.
  //
  // Angles are in radians. 45 degrees of yaw and 35 of pitch are the textbook
  // isometric; the focal point is raised 0.4 m to centre the arm instead of
  // its base.
  auto * camera = manager_->getViewManager()->getCurrent();
  if (!camera) {
    return;
  }
  auto apply = [camera](const char * name, double value) {
      if (auto * p = camera->subProp(name)) {
        p->setValue(value);
      }
    };
  apply("Yaw", 0.785);
  apply("Pitch", 0.615);
  apply("Distance", 2.2);
  // The focal point is a vector, and its components are child properties:
  // setting a "0;0;0.4" string depends on how RViz parses it, and this does
  // not depend on anything.
  if (auto * focal = camera->subProp("Focal Point")) {
    if (auto * z = focal->subProp("Z")) {
      z->setValue(0.4);
    }
  }
}

void View::measureFps()
{
  if (!manager_) {
    return;
  }
  const uint64_t frames_now = manager_->getFrameCount();
  const qint64 now_ms = QDateTime::currentMSecsSinceEpoch();
  const qint64 past = now_ms - measured_at_;
  if (past <= 0) {
    return;
  }
  emit fpsChanged((frames_now - frames_) * 1000.0 / past);
  frames_ = frames_now;
  measured_at_ = now_ms;
}

void View::showAxes(bool visible)
{
  if (axes_display_) {
    axes_display_->setEnabled(visible);
  }
}

void View::showTree(bool visible)
{
  // The TF tree helps to understand why the arm is where it is, and gets in
  // the way of looking at the arm: with six joints it hides the model. That is
  // why it is toggled instead of chosen once.
  if (tf_) {
    tf_->setEnabled(visible);
  }
}

void View::release()
{
  if (!mounted_) {
    return;
  }
  mounted_ = false;
  if (no_model_) {
    no_model_->hide();
  }
  // The timer first: if it keeps firing while the manager is destroyed, it
  // counts frames of something that is gone.
  if (fps_timer_) {
    fps_timer_->stop();
  }
  // The order matters and is not negotiable: the paint loop stops first,
  // because a half-drawn frame on a destroyed manager takes the process down
  // on shutdown -- an ugly way to end well.
  if (manager_) {
    manager_->stopUpdate();
    delete manager_;
    manager_ = nullptr;
  }
  robot_ = nullptr;
  tool_ = nullptr;
  tf_ = nullptr;
  axes_display_ = nullptr;
  node_.reset();
}

void View::retranslate()
{
  tree_->setText(T("view_tree"));
  axes_->setText(T("view_axes"));
  axes_->setToolTip(T("view_axes_help"));
  no_model_->setText(noModelText());
  placeNoModel();
  if (!mounted_) {
    notice_->setText(QStringLiteral("%1\n\n%2")
      .arg(T("canvas_title"), T("view_mounting")));
  }
}

}  // namespace barc_gui
