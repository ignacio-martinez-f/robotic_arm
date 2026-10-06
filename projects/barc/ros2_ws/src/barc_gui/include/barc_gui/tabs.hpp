// The tabs that are not Status.
//
// The motion tab, top to bottom: the mode, where the tip is, and what moves
// it. That order answers the three questions in the order they are asked --
// can I move, where am I, move -- and the first one is ANCHORED, outside the
// scrolling area: knowing whether the arm accepts commands cannot depend on
// having scrolled up.
//
// WHAT IS OFFERED IS WHAT input_router KNOWS HOW TO DO, and not one thing
// more. Its vocabulary is this window's specification: a button for something
// that is not there would have to bypass the node, and then there would be two
// doors through which to command the arm. That is why there is no speed
// control -- `set_speed` does not exist -- and the jog knows x, y, z, rx, ry,
// rz and j1..j6.
//
// CARTESIAN ONLY: the curvilinear systems are frozen, as each one touches every layer.

#ifndef BARC_GUI__TABS_HPP_
#define BARC_GUI__TABS_HPP_

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QRadioButton>
#include <QLineEdit>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QWidget>

#include "barc_gui/status_panels.hpp"
#include "barc_gui/bridge.hpp"
#include "barc_gui/units.hpp"

namespace barc_gui
{

class NoWheelCombo;   // in window.hpp
class ModePanel;  // in window.hpp

/// Where the tip is, drawn instead of written.
/**
 * Six numbers with their axis in front, in two blocks -- position and
 * orientation -- and each letter in the colour that axis has in the 3D view.
 * A line of running text fits in less space and reads worse: commas have to
 * be counted to find the Y, and there is no room left for the orientation.
 *
 * And the work space is chosen HERE, because this is where its numbers show.
 * Choosing it somewhere else would mean going back and forth to check that
 * the change did what was expected.
 */
class CoordinatesPanel : public QGroupBox
{
  Q_OBJECT

public:
  explicit CoordinatesPanel(Bridge * bridge);

  void setTcp(const TcpReading & tcp);
  /// The joint angles, on one line. It does not replace the panel in the
  /// status tab: there each one has its encoder and its backlash, here only
  /// the number, because while moving it helps to know where they are without
  /// switching tabs.
  void setJoints(const JointReadings & joints);
  /// The active space and its origin, as the system states them.
  void refresh(const barc_interfaces::msg::SystemState & state);
  void retranslate();

private:
  void draw();

  Bridge * bridge_ {nullptr};
  QLabel * e_position_ {nullptr};
  QLabel * e_orientation_ {nullptr};
  QLabel * value_[6] {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  /// The three angle ones change with the unit; the mm ones, never.
  QLabel * unit_[6] {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  QLabel * e_space_ {nullptr};
  NoWheelCombo * space_ {nullptr};
  QLabel * notice_ {nullptr};
  QLabel * joints_ {nullptr};
  JointReadings last_joints_;

  TcpReading tcp_;
  double origin_[3] {0.0, 0.0, 0.0};
  bool origin_set_ {false};
  int active_space_ {0};
  /// So as not to resend `set_work_space` when the combo changes because the
  /// system moved it: that would be asking it to do what it already did.
  bool setting_space_ {false};
};

/// Jog, step and frame. Everything that moves the arm by hand.
class MotionTab : public QWidget
{
  Q_OBJECT

public:
  explicit MotionTab(Bridge * bridge);

  void refresh(const barc_interfaces::msg::SystemState & state);
  void setTcp(const TcpReading & tcp);
  void setJoints(const JointReadings & joints);
  void retranslate();
  /// Deletes a saved point. 0 deletes them all. Called by the command line.
  void deletePoint(int slot_idx);

  /// The recording mark of this tab's mode band (ModePanel::setRecording).
  void setRecording(bool active, int steps);

public slots:
  /// The pad pressing this tab's own buttons, the Goals box's: `point_save`
  /// is Take and +, `point_prev` and `point_next` choose in the list, and
  /// `point_go` is Go for the chosen point.
  void padRequest(QString what);

signals:
  /// The angle unit changed. Nothing is repainted from here: the window is in
  /// charge, being the only one that can reach every panel.
  void unitChanged();
  /// A line for the window's log. This panel cannot reach it on its own --
  /// the log belongs to the window -- and giving it a slot of its own would
  /// be a second place where messages show up.
  void notice(int level, QString key, QString a1, QString a2);
  /// The recording mark of the mode band was pressed.
  void recordingPressed();

private:
  QWidget * buildJogPad();
  /// The three rotations, in the same grid as the pad so they sit at the
  /// same height as their rows.
  void addRotations(QGridLayout * grid);
  QWidget * buildJoints();
  /// A jog button: asks for `jog <sign><axis>` and that is all.
  QPushButton * jogButton(const QString & label, const QString & axis);
  /// The smaller button of the joints: there are six pairs plus their field.
  QPushButton * jointButton(const QString & label, const QString & axis);
  /// The goals section: go to a point, typed or saved.
  QWidget * buildGoals();
  /// The left column: how to get there.
  void addPathRow(QGridLayout * grid);
  /// The middle one: where to.
  void addCoordinateRows(QGridLayout * grid);
  /// The right one: the session's points and the two buttons.
  void addPointRows(QGridLayout * grid);
  /// Saves what is in the fields into the first free slot.
  void savePoint();
  /// What a work space is called, for the log.
  static QString spaceName(int which);
  /// Loads a saved point into the fields, and returns to its space.
  void loadPoint(int slot_idx);
  /// Rebuilds the list with the occupied slots.
  void rebuildPoints();
  /// What a slot is called, for the list and for the log.
  static QString pointName(int slot_idx);
  /// The slot whose point is exactly what is typed, or -1.
  int matchingPoint() const;
  /// Sends the goal typed in the fields.
  void sendGoal();
  /// Copies the current reading into the fields, to start from where it is.
  void takeCurrent();
  /// The round HOME in the middle of the pad.
  QPushButton * homeButton();
  void sendStep();
  /// Jumps to the list value closest to multiplying by `factor`.
  void scaleStep(double factor);
  /// Rewrites the two combos: the angular list changes with the unit.
  void rebuildSteps();

  Bridge * bridge_ {nullptr};

  /// Anchored at the top, outside the scroll. See the file header.
  ModePanel * mode_ {nullptr};
  CoordinatesPanel * coords_ {nullptr};
  QGroupBox * g_jog_ {nullptr};
  QGroupBox * g_goals_ {nullptr};

  QPushButton * home_pad_ {nullptr};

  // Goals.
  QVector<QLineEdit *> goal_pos_;      // X, Y, Z in mm
  QVector<QLineEdit *> goal_ori_;      // R, P, Y in the current unit
  QRadioButton * goal_ptp_ {nullptr};
  QRadioButton * goal_lin_ {nullptr};
  QPushButton * goal_take_ {nullptr};
  QPushButton * goal_go_ {nullptr};
  QPushButton * goal_clear_ {nullptr};
  QRadioButton * goal_circ_ {nullptr};
  QLineEdit * goal_radius_ {nullptr};
  QLineEdit * goal_angle_ {nullptr};
  QPushButton * goal_turn_ {nullptr};
  bool arc_clockwise_ {false};
  QLabel * e_circ_r_ {nullptr};
  QLabel * e_circ_a_ {nullptr};
  NoWheelCombo * points_ {nullptr};
  QPushButton * goal_save_ {nullptr};
  QPushButton * goal_delete_ {nullptr};

  /// A point of the session.
  /**
   * THE POINT BELONGS TO ITS SPACE. The numbers are kept as they were typed
   * AND so is the space they were typed in; loading it returns to that space
   * and the figures mean the same thing again. That is what makes a relative
   * space useful: if the zero is set again because the fixture moved, the
   * point moves with it, which is exactly what was wanted when it was
   * measured from there.
   *
   * Angles are in degrees and do not depend on the space: setting a zero
   * shifts the origin, it does not rotate anything.
   *
   * `has` keeps the blank fields. A point can be partial -- "X at 150 and
   * the rest wherever it is" is a whole goal -- and saving it filled in would
   * invent five numbers nobody asked for.
   */
  struct SavedPoint
  {
    bool used {false};
    int space {0};
    bool has[6] {false, false, false, false, false, false};
    double value[6] {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  };
  static constexpr int kMaxPoints = 10;
  SavedPoint saved_[kMaxPoints];
  /// The slot savePoint last filled, or -1 if it saved nothing: how the
  /// pad's "save" knows which point to leave chosen.
  int last_saved_ {-1};

  /// How one component of a point is written in the fields.
  /**
   * It sits down here and not with the others because it needs SavedPoint,
   * and the type is declared in this same section: in C++ order matters
   * inside the class.
   */
  QString written(const SavedPoint & p, int i) const;
  /// The last reading, for the take-current button. It comes RAW from the
  /// base, like the one the coordinates panel paints.
  TcpReading last_tcp_;
  /// The origin of the active space, in mm. What has to be subtracted from
  /// the reading to get the same number that is read above.
  double goal_origin_[3] {0.0, 0.0, 0.0};
  /// Which space is active now, to know which one a point is saved in.
  int goal_space_ {0};
  bool goal_origin_set_ {false};
  /// The space requested when loading a point, until the state that
  /// confirms it arrives. -1 when none is pending.
  int requested_space_ {-1};
  QString requested_point_;
  /// How many states have arrived without the change showing. A change that
  /// does not happen does not announce itself, and staying silent would leave
  /// fields holding numbers from another reference.
  int space_waits_ {0};
  QLabel * e_step_ {nullptr};
  /// Steps from a LIST, not from a free field. A step the machine cannot take
  /// is a screen that lies, and a free field lets anyone type any. See the
  /// constructor.
  NoWheelCombo * step_mm_ {nullptr};
  NoWheelCombo * step_deg_ {nullptr};
  std::vector<double> steps_mm_;
  std::vector<double> steps_deg_;
  QPushButton * times10_ {nullptr};
  QPushButton * div10_ {nullptr};
  /// Degrees or radians, for the WHOLE window. It lives with the steps
  /// because that is where an angle is typed for the first time.
  QPushButton * unit_ {nullptr};
  /// The angular step ALWAYS in degrees. The field shows whichever unit is
  /// set, but the real number is kept in a single unit: converting back from
  /// the field every time would pile up the round-trip rounding.
  double step_deg_degrees_ {1.0};
  double step_mm_value_ {1.0};
  std::vector<QLineEdit *> joint_fields_;

};

/// A tab that does not exist yet.
/**
 * It is there on purpose and not hidden: where each thing goes is decided
 * once, and a tab that appears halfway moves all the others when the
 * operator had already learnt where they were.
 */
class EmptyTab : public QWidget
{
  Q_OBJECT

public:
  explicit EmptyTab(const char * title_key);
  void retranslate();

private:
  QLabel * text_ {nullptr};
  const char * title_key_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__TABS_HPP_
