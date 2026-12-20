// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Tool tab: the library of sheets, the tool on the arm, and its channels
// and actions.
//
// WHAT A TOOL IS, IS NOT DECIDED HERE
//   tool_manager keeps the library (one YAML sheet per tool), the tool fitted
//   and the state of its channels, and publishes them: /tool_library and
//   /tool_state. This tab paints both and asks through the door for every
//   change: set_tool, tool, tool_set, tool_save_action. The pad's tool key
//   goes through the same door, so what one does shows on the other.
//
// THE LIBRARY IS A FOLDER
//   The top row is the Routines tab's: a drop-down of the sheets and a button
//   that opens the folder they are in. Writing, copying and deleting a tool
//   is done there, on its file, with the README beside them; tool_manager
//   reads the folder again by itself and the drop-down follows. A sheet with
//   errors is listed all the same, and its errors are shown under it.
//
// THE MENU IS THE SHEET
//   Nothing under the library is written for a particular tool. Each output
//   of the fitted tool's sheet becomes a control in its PHYSICAL unit -- a
//   number with Go and a min/max button for a servo or a PWM, a switch for
//   a digital one --,
//   each input a reading with its meaning, each action a button. A new tool
//   is a new sheet, and its menu comes with it.
//
// CHANGING TOOLS ASKS FIRST
//   Every taught point is the TCP's: fitting another tool moves where every
//   cartesian point of every routine IS. So mounting and removing say how the
//   TCP and the payload change, and wait for a yes.

#ifndef BARC_GUI__TOOL_TAB_HPP_
#define BARC_GUI__TOOL_TAB_HPP_

#include <vector>

#include <QString>
#include <QWidget>

#include <barc_interfaces/msg/system_state.hpp>
#include <barc_interfaces/msg/tool_library.hpp>
#include <barc_interfaces/msg/tool_state.hpp>

#include "barc_gui/bridge.hpp"

class QCheckBox;
class QDoubleSpinBox;
class QFrame;
class QGridLayout;
class QGroupBox;
class QProgressBar;
class QLabel;
class QPushButton;
class QToolButton;

namespace barc_gui
{

class ModePanel;
class NoWheelCombo;

class ToolTab : public QWidget
{
  Q_OBJECT

public:
  explicit ToolTab(Bridge * bridge);

  void refresh(const barc_interfaces::msg::SystemState & state);
  void retranslate();
  /// Repaints what other nodes wrote -- why an action failed, why a sheet is
  /// wrong -- when its translation arrives.
  void repaintForeign();
  /// Opens the library's folder in the file manager. False when tool_manager
  /// has not said where it is yet.
  bool openFolder();

signals:
  /// A line for the window's log.
  void notice(int level, QString key, QString a1, QString a2);

private:
  using State = barc_interfaces::msg::ToolState;
  using Library = barc_interfaces::msg::ToolLibrary;
  using Channel = barc_interfaces::msg::ToolChannel;

  /// One output or input of the fitted tool, on screen.
  struct Row
  {
    QString name;
    uint8_t direction {0};
    QString signal;
    QLabel * label {nullptr};
    QLabel * value {nullptr};
    QDoubleSpinBox * number {nullptr};
    QCheckBox * toggle {nullptr};
    QPushButton * apply {nullptr};
    /// Min/max: the two ends of an output's range, one click each way.
    QPushButton * ends {nullptr};
    QString unit;
    double scale {10.0};       // decides the decimals of the number
    double range_min {0.0};
    double range_max {1.0};
    /// The operator has prepared a value that Go has not sent yet: the
    /// controls stop following the real position until it is sent.
    bool pending {false};
    /// A reading in the inputs of where a servo output IS, worked out from
    /// where it was sent and its speed: a servo does not report it.
    bool estimate {false};
  };

  void onTool(State::ConstSharedPtr tool);
  void onLibrary(Library::ConstSharedPtr library);
  /// The channel rows, built again when the fitted tool changes; otherwise
  /// only their values are painted (`paintChannels`), so a control being
  /// dragged is not pulled from under the mouse.
  void buildChannels();
  void paintChannels();
  void paintFitted();
  void buildActions();
  void fillLibrary();
  void paintSelection();
  /// What can be pressed, for the tool and the system as they are.
  void sync();

  void setChannel(const QString & name, double value);
  void mountSelected();
  void removeFitted();
  void saveAction();

  const barc_interfaces::msg::ToolEntry * selected() const;
  /// What fitting an external tool starts, one bullet per entry.
  QString startList(const barc_interfaces::msg::ToolEntry & e) const;
  QString channelText(const Channel & c) const;
  /// An output's reading: where it was SENT (its target).
  QString targetText(const Channel & c) const;
  /// Whether the tool may be worked by hand now (the door refuses otherwise).
  bool handsAllowed() const;
  /// Whether the tool may be changed now: the arm still and no routine.
  bool changeAllowed() const;

  Bridge * bridge_ {nullptr};
  State::ConstSharedPtr tool_;
  Library::ConstSharedPtr library_;
  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};
  /// The tool and channels the rows were built for.
  QString built_for_;

  ModePanel * mode_ {nullptr};

  QGroupBox * g_lib_ {nullptr};
  QLabel * e_tool_ {nullptr};
  NoWheelCombo * tools_ {nullptr};
  QToolButton * folder_ {nullptr};
  QLabel * detail_ {nullptr};
  QPushButton * mount_ {nullptr};
  QPushButton * remove_ {nullptr};

  /// First on the page: the fitted tool's name and how it is now.
  QFrame * now_ {nullptr};
  QLabel * name_ {nullptr};
  /// Further down: what it is, from its sheet.
  QGroupBox * g_fitted_ {nullptr};
  QLabel * desc_ {nullptr};
  QLabel * mount_line_ {nullptr};
  QLabel * mass_ {nullptr};
  QLabel * status_ {nullptr};
  QLabel * simulated_ {nullptr};
  /// An external tool (driver: external): how its node is, its live
  /// readings, and the running action's progress.
  QLabel * node_ {nullptr};
  QLabel * values_ {nullptr};
  QProgressBar * progress_ {nullptr};

  QGroupBox * g_out_ {nullptr};
  QGridLayout * out_grid_ {nullptr};
  QGroupBox * g_in_ {nullptr};
  QGridLayout * in_grid_ {nullptr};
  std::vector<Row> rows_;

  QGroupBox * g_act_ {nullptr};
  QGridLayout * act_grid_ {nullptr};
  std::vector<QPushButton *> action_buttons_;
  /// The value of each action that takes one (ToolArg), beside its button.
  std::vector<QDoubleSpinBox *> action_values_;
  QLabel * toggle_ {nullptr};
  QPushButton * save_action_ {nullptr};
};

}  // namespace barc_gui

#endif  // BARC_GUI__TOOL_TAB_HPP_
