// Help > Pad map: the pad drawn, with what each control does right now.
//
// WHAT IT SHOWS COMES FROM THE PAD, NOT FROM HERE
//   gamepad_driver publishes on /controller_bindings what each control does
//   in the active profile -- and the profile follows the system's state --
//   so the map changes by itself on entering TEACH, a route, the stop. Nothing
//   here knows which button does what: a profile rearranged in its YAML file
//   shows as it is, with no change to this file.
//
// WHAT IT SAYS IS SAID HERE
//   The words are the interface's, chosen by ACTION (pad_act_* in texts.cpp),
//   so the map follows the interface's language. The label in the message is
//   only the fallback for an action this file does not know.
//
// LIVE
//   /joy lights up what is being pressed: the buttons fill, the sticks' knobs
//   move, the triggers fill as far as they are pressed. It is how the pad is
//   learnt, and how it is checked: a control that does not light up does not
//   reach the system.
//
// THE LAYOUT IS THIS PAD'S
//   The positions in pad_map.cpp (kSpots) are those of the "glap.play p/1",
//   the pad of BARC, and so are the joy indices (kButtons, kAxis*), which
//   mirror gamepad_driver's tables. Another pad is another table.

#ifndef BARC_GUI__PAD_MAP_HPP_
#define BARC_GUI__PAD_MAP_HPP_

#include <QDialog>
#include <QWidget>

#include "barc_gui/readings.hpp"

class QLabel;
class QTimer;

namespace barc_gui
{

/// The pad, drawn and labelled. It only paints: PadMap feeds it.
class PadCanvas : public QWidget
{
public:
  explicit PadCanvas(QWidget * parent = nullptr);

  void setPad(const PadState & pad) {pad_ = pad; update();}
  /// The controls as they are, already filtered: an axis that has not been
  /// seen in mid travel counts as at rest (see PadMap::setInput).
  void setInput(const PadInput & input) {input_ = input; update();}
  /// Whether there is a pad to show: without one everything is drawn grey.
  void setLive(bool live) {live_ = live; update();}

  QSize sizeHint() const override;
  QSize minimumSizeHint() const override;

protected:
  void paintEvent(QPaintEvent * event) override;

private:
  /// The binding of a control, or null.
  const PadBinding * binding(const QString & control) const;
  /// What a control does now, in the interface's words; empty if nothing.
  QString textFor(const QString & control) const;
  /// The words for an action, in the context of the active profile.
  QString actionText(const PadBinding & b) const;
  bool pressed(int button) const;
  float axis(int index) const;
  bool jogs() const;

  PadState pad_;
  PadInput input_;
  bool live_ {false};
};

/// The window: a line of state on top, the drawing, a note below.
class PadMap : public QDialog
{
  Q_OBJECT

public:
  explicit PadMap(QWidget * parent = nullptr);
  void retranslate();

public slots:
  void setPad(barc_gui::PadState pad);
  void setInput(barc_gui::PadInput input);
  /// Whether gamepad_driver is alive, from the nodes' heartbeats.
  void setNodes(barc_gui::NodeReadings nodes);

private:
  void refresh();

  QLabel * header_ {nullptr};
  QLabel * note_ {nullptr};
  PadCanvas * canvas_ {nullptr};
  QTimer * timer_ {nullptr};

  PadState pad_;
  bool driver_alive_ {false};
  /// When /joy last arrived (QDateTime ms), or -1. joy_node repeats its
  /// message at 20 Hz while a pad is there, so a silence of a second and a
  /// half is no pad.
  qint64 input_at_ {-1};
  /// AN AXIS COUNTS FOR NOTHING UNTIL IT HAS BEEN SEEN IN MID TRAVEL, as in
  /// gamepad_driver: a pad that has just connected reports sticks at full
  /// deflection and triggers half pressed that nobody touched. Reset when
  /// the pad has been away.
  QVector<bool> axis_live_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__PAD_MAP_HPP_
