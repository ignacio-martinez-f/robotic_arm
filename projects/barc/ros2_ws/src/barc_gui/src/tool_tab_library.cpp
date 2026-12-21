// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// ToolTab (tool_tab.hpp): the drop-down of sheets, the library's folder and the
// chosen sheet's details. The rest of the class is in tool_tab.cpp,
// tool_tab_build.cpp and tool_tab_orders.cpp.

#include "barc_gui/tool_tab.hpp"

#include <QCheckBox>
#include <QColor>
#include <QDesktopServices>
#include <QDoubleSpinBox>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QSignalBlocker>
#include <QString>
#include <QStringList>
#include <QToolButton>
#include <QUrl>

#include "barc_gui/number_text.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/wrapped_tip.hpp"
#include "barc_gui/mode_panel.hpp"
#include "barc_gui/no_wheel_combo.hpp"

namespace barc_gui
{

void ToolTab::fillLibrary()
{
  const QString keep = tools_->currentData().toString();
  const QString fitted = tool_ ? QString::fromStdString(tool_->name) : QString();
  QSignalBlocker b(tools_);
  tools_->clear();
  int pick = -1;
  if (library_) {
    for (const auto & e : library_->tools) {
      const QString name = QString::fromStdString(e.name);
      QString text = name;
      if (name == fitted) {
        text = T("tool_item_fitted").arg(name);
      } else if (!e.valid) {
        text = T("tool_item_invalid").arg(name);
      }
      tools_->addItem(text, name);
      const int i = tools_->count() - 1;
      tools_->setItemData(i, bridge_->text(QString::fromStdString(e.description)),
        Qt::ToolTipRole);
      if (!e.valid) {
        tools_->setItemData(i, QColor(QStringLiteral("#c0392b")), Qt::ForegroundRole);
      }
      if (name == keep || (keep.isEmpty() && name == fitted)) {
        pick = i;
      }
    }
    const QString path = QString::fromStdString(library_->folder);
    folder_->setEnabled(!path.isEmpty());
    folder_->setToolTip(wrapped(T("tool_folder_help").arg(path)));
  } else {
    folder_->setEnabled(false);
    folder_->setToolTip(wrapped(T("tool_no_library")));
  }
  tools_->setCurrentIndex(pick >= 0 ? pick : (tools_->count() > 0 ? 0 : -1));
  tools_->setToolTip(tools_->currentData(Qt::ToolTipRole).toString());
  paintSelection();
}

bool ToolTab::openFolder()
{
  if (!library_ || library_->folder.empty()) {
    return false;
  }
  const QString path = QString::fromStdString(library_->folder);
  if (!QDesktopServices::openUrl(QUrl::fromLocalFile(path))) {
    RCLCPP_WARN(bridge_->node()->get_logger(),
      "could not open %s in the file manager", qUtf8Printable(path));
  }
  return true;
}

const barc_interfaces::msg::ToolEntry * ToolTab::selected() const
{
  if (!library_ || tools_->currentIndex() < 0) {
    return nullptr;
  }
  const QString name = tools_->currentData().toString();
  for (const auto & e : library_->tools) {
    if (QString::fromStdString(e.name) == name) {
      return &e;
    }
  }
  return nullptr;
}

void ToolTab::paintSelection()
{
  const auto * e = selected();
  if (e == nullptr) {
    detail_->setStyleSheet(QStringLiteral("color: #888;"));
    detail_->setText(library_ ? T("tool_library_empty") : T("tool_no_library"));
    return;
  }
  if (e->valid) {
    detail_->setStyleSheet(QStringLiteral("color: #555;"));
    QString text = T("tool_detail").arg(bridge_->text(QString::fromStdString(e->description)),
      num(e->mass, 3));
    if (e->external) {
      text += QStringLiteral("\n") + (e->start.empty() ? T("tool_detail_external_nothing") :
        T("tool_detail_external").arg(startList(*e)));
    }
    detail_->setText(text);
    return;
  }
  QStringList lines;
  for (const auto & err : e->errors) {
    lines << QStringLiteral("• ") + bridge_->text(QString::fromStdString(err));
  }
  detail_->setStyleSheet(QStringLiteral("color: #c0392b;"));
  detail_->setText(T("tool_detail_errors") + QStringLiteral("\n") + lines.join(QLatin1Char('\n')));
}

}  // namespace barc_gui
