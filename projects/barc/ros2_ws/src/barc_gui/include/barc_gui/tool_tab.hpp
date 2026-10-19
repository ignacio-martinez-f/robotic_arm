// The Tool tab: the tool on the arm, its channels and actions, and the
// library of sheets it comes from.
//
// WHAT A TOOL IS, IS NOT DECIDED HERE
//   tool_manager keeps the library (one YAML sheet per tool), the tool fitted
//   and the state of its channels, and publishes them: /tool_library and
//   /tool_state. This tab paints both and asks through the door for every
//   change: set_tool, tool, tool_set, tool_save, tool_delete,
//   tool_save_action. The pad's tool key goes through the same door, so what
//   one does shows on the other.
//
// THE MENU IS THE SHEET
//   Nothing on the page below the library is written for a particular tool.
//   Each output of the fitted tool's sheet becomes a control in its PHYSICAL
//   unit -- a slider and a number for a servo or a PWM, a switch for a
//   digital one --, each input a reading with its meaning, each action a
//   button. A new tool is a new sheet, and its menu comes with it.
//
// CHANGING TOOLS ASKS FIRST
//   Every taught point is the TCP's: fitting another tool moves where every
//   cartesian point of every route IS. So mounting and removing say how the
//   TCP and the payload change, and wait for a yes.
//
// THE EDITOR CHECKS AS YOU TYPE
//   A sheet is checked by tool_manager itself (EditTool OP_VALIDATE, asked
//   straight: checking moves nothing), so the editor and the library can
//   never disagree about what is right. Only a right sheet can be saved.

#ifndef BARC_GUI__TOOL_TAB_HPP_
#define BARC_GUI__TOOL_TAB_HPP_

#include <map>
#include <vector>

#include <QDialog>
#include <QString>
#include <QStringList>
#include <QWidget>

#include <barc_interfaces/msg/system_state.hpp>
#include <barc_interfaces/msg/tool_library.hpp>
#include <barc_interfaces/msg/tool_state.hpp>

#include "barc_gui/bridge.hpp"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QGridLayout;
class QGroupBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QPlainTextEdit;
class QPushButton;
class QSlider;
class QTimer;

namespace barc_gui
{

class ModePanel;

/// Writes a sheet: a new one, a copy, or one already in the library.
class ToolEditor : public QDialog
{
  Q_OBJECT

public:
  using Library = barc_interfaces::msg::ToolLibrary;

  /// `previous` is the name the sheet has in the library, empty for a new one
  /// or a copy; `name` and `text` are what the editor opens with.
  ToolEditor(Bridge * bridge, Library::ConstSharedPtr library, const QString & previous,
    const QString & name, const QString & text, QWidget * parent);

private:
  void check();
  void onValidated(qulonglong ticket, bool valid, QStringList errors);
  void insertBlock();
  void save();
  void paintErrors();

  Bridge * bridge_ {nullptr};
  Library::ConstSharedPtr library_;
  QString previous_;
  QLineEdit * name_ {nullptr};
  QPlainTextEdit * text_ {nullptr};
  QComboBox * blocks_ {nullptr};
  QLabel * verdict_ {nullptr};
  QPushButton * save_ {nullptr};
  QTimer * debounce_ {nullptr};
  qulonglong ticket_ {0};
  bool valid_ {false};
  QStringList errors_;
};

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
    QSlider * slider {nullptr};
    QDoubleSpinBox * number {nullptr};
    QCheckBox * toggle {nullptr};
    QPushButton * apply {nullptr};
    double scale {10.0};       // slider steps per unit
  };

  void onTool(State::ConstSharedPtr tool);
  void onLibrary(Library::ConstSharedPtr library);
  /// The channel rows, built again when the fitted tool changes; otherwise
  /// only their values are painted (`paintChannels`), so a slider being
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
  void newSheet();
  void duplicateSheet();
  void editSheet();
  void deleteSheet();
  void saveAction();

  const barc_interfaces::msg::ToolEntry * selected() const;
  QString channelText(const Channel & c) const;
  /// Whether the tool may be worked by hand now (the door refuses otherwise).
  bool handsAllowed() const;
  /// Whether the tool may be changed now: the arm still and no route.
  bool changeAllowed() const;

  Bridge * bridge_ {nullptr};
  State::ConstSharedPtr tool_;
  Library::ConstSharedPtr library_;
  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};
  /// The tool and channels the rows were built for.
  QString built_for_;

  ModePanel * mode_ {nullptr};

  QGroupBox * g_fitted_ {nullptr};
  QLabel * name_ {nullptr};
  QLabel * desc_ {nullptr};
  QLabel * mount_ {nullptr};
  QLabel * mass_ {nullptr};
  QLabel * status_ {nullptr};
  QLabel * simulated_ {nullptr};
  QPushButton * remove_ {nullptr};

  QGroupBox * g_out_ {nullptr};
  QGridLayout * out_grid_ {nullptr};
  QGroupBox * g_in_ {nullptr};
  QGridLayout * in_grid_ {nullptr};
  std::vector<Row> rows_;

  QGroupBox * g_act_ {nullptr};
  QGridLayout * act_grid_ {nullptr};
  std::vector<QPushButton *> action_buttons_;
  QLabel * toggle_ {nullptr};
  QPushButton * save_action_ {nullptr};

  QGroupBox * g_lib_ {nullptr};
  QListWidget * list_ {nullptr};
  QLabel * detail_ {nullptr};
  QLabel * folder_ {nullptr};
  QPushButton * mount_btn_ {nullptr};
  QPushButton * new_ {nullptr};
  QPushButton * duplicate_ {nullptr};
  QPushButton * edit_ {nullptr};
  QPushButton * delete_ {nullptr};
};

}  // namespace barc_gui

#endif  // BARC_GUI__TOOL_TAB_HPP_
