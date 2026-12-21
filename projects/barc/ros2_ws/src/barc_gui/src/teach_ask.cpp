// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The questions of TeachAsk and stepName, declared in teach_ask.hpp.

#include "barc_gui/teach_ask.hpp"

#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QRegularExpression>
#include <QWidget>

#include "barc_gui/texts.hpp"

namespace barc_gui
{

namespace
{

using Step = barc_interfaces::msg::RoutineStep;
using Sys = barc_interfaces::msg::SystemState;

/// A question with two answers, the cautious one by default.
bool confirm(QWidget * parent, const QString & text, const QString & yes)
{
  QMessageBox box(parent);
  box.setWindowTitle(T("teach_confirm_title"));
  box.setIcon(QMessageBox::Warning);
  box.setText(text);
  auto * go = box.addButton(yes, QMessageBox::AcceptRole);
  auto * cancel = box.addButton(T("quit_cancel"), QMessageBox::RejectRole);
  box.setDefaultButton(qobject_cast<QPushButton *>(cancel));
  box.exec();
  return box.clickedButton() == go;
}

}  // namespace

QString stepName(const Step & s)
{
  return QString::fromStdString(s.kind == Step::KIND_TOOL ? s.action : s.point.name);
}

// ---------------------------------------------------------------- TeachAsk
bool TeachAsk::paused(const State * teach, bool has_state, const Sys & state)
{
  return teach != nullptr && teach->active &&
         (!has_state || state.base_mode != Sys::MODE_TEACH);
}

QString TeachAsk::cursorName(const State & teach)
{
  if (teach.cursor < 0 || teach.cursor >= static_cast<int>(teach.steps.size())) {
    return QString();
  }
  return stepName(teach.steps[teach.cursor]);
}

bool TeachAsk::cursorOnPoint(const State & teach)
{
  return teach.cursor >= 0 && teach.cursor < static_cast<int>(teach.steps.size()) &&
         teach.steps[teach.cursor].kind == Step::KIND_MOVE;
}

void TeachAsk::reteach(QWidget * parent, Bridge * bridge, const State & teach)
{
  if (confirm(parent, T("teach_confirm_reteach").arg(cursorName(teach)),
    T("teach_reteach")))
  {
    bridge->request(QStringLiteral("teach_reteach"));
  }
}

void TeachAsk::remove(QWidget * parent, Bridge * bridge, const State & teach)
{
  if (confirm(parent, T("teach_confirm_delete").arg(teach.cursor + 1).arg(cursorName(teach)),
    T("teach_delete")))
  {
    bridge->request(QStringLiteral("teach_delete"));
  }
}

void TeachAsk::discard(QWidget * parent, Bridge * bridge, const State & teach)
{
  if (confirm(parent, T("teach_confirm_discard").arg(teach.steps.size()),
    T("teach_discard")))
  {
    bridge->request(QStringLiteral("teach_discard"));
  }
}

void TeachAsk::finish(QWidget * parent, Bridge * bridge, const State & teach)
{
  // THE NAME AND THE FOLDER, ASKED NOW. The folder is the library's unless
  // the session started from a routine kept elsewhere; any other can be typed
  // or picked, and the dialog says what that costs: a routine outside the
  // library is not in the Routines list until its folder is made the library.
  const QString library = QString::fromStdString(teach.library_path);
  const QString origin = QString::fromStdString(teach.origin_name);
  const QString origin_folder = QString::fromStdString(teach.origin_folder);

  QDialog dialog(parent);
  dialog.setWindowTitle(T("teach_finish_title"));
  auto * form = new QFormLayout(&dialog);
  auto * name = new QLineEdit(origin);
  name->setMinimumWidth(320);
  form->addRow(T("teach_finish_name"), name);
  auto * folder = new QLineEdit(origin_folder.isEmpty() ? library : origin_folder);
  auto * browse = new QPushButton(T("teach_finish_browse"));
  auto * folder_row = new QHBoxLayout();
  folder_row->addWidget(folder, 1);
  folder_row->addWidget(browse);
  form->addRow(T("teach_finish_folder"), folder_row);
  // What the routine is for: what a routine written by hand says in its first
  // lines, and what the library shows under its name.
  auto * about = new QLineEdit(QString::fromStdString(teach.description));
  form->addRow(T("teach_finish_desc"), about);
  auto * note = new QLabel();
  note->setWordWrap(true);
  note->setStyleSheet(QStringLiteral("color: #8a6d3b;"));
  form->addRow(note);
  auto * buttons = new QDialogButtonBox();
  auto * save = buttons->addButton(T("teach_finish_save"), QDialogButtonBox::AcceptRole);
  buttons->addButton(T("quit_cancel"), QDialogButtonBox::RejectRole);
  form->addRow(buttons);

  static const QRegularExpression safe(QStringLiteral("^[A-Za-z0-9][A-Za-z0-9 _.-]{0,63}$"));
  auto check = [&]() {
      const bool named = safe.match(name->text().trimmed()).hasMatch();
      const QString where = QDir::cleanPath(folder->text().trimmed());
      QStringList notes;
      if (!name->text().trimmed().isEmpty() && !named) {
        notes << T("teach_finish_bad_name");
      }
      if (!where.isEmpty() && where != QDir::cleanPath(library)) {
        notes << T("teach_finish_outside");
      }
      note->setText(notes.join(QStringLiteral("\n")));
      note->setVisible(!notes.isEmpty());
      save->setEnabled(named && !where.isEmpty());
    };
  QObject::connect(name, &QLineEdit::textChanged, &dialog, check);
  QObject::connect(folder, &QLineEdit::textChanged, &dialog, check);
  QObject::connect(browse, &QPushButton::clicked, &dialog, [&]() {
      const QString picked = QFileDialog::getExistingDirectory(
        &dialog, T("teach_finish_title"), folder->text());
      if (!picked.isEmpty()) {
        folder->setText(picked);
      }
    });
  QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  check();
  name->setFocus();
  if (dialog.exec() != QDialog::Accepted) {
    return;
  }

  const QString chosen = name->text().trimmed();
  const QString where = QDir::cleanPath(folder->text().trimmed());
  // Replacing a routine is asked here, where there is somebody to ask. The one
  // the session started from is the exception: finishing over it is what
  // teaching on a copy of it was for.
  bool overwrite = false;
  const bool same = chosen == origin && where == QDir::cleanPath(origin_folder);
  if (!same && QFileInfo::exists(where + QStringLiteral("/") + chosen + QStringLiteral(".yaml"))) {
    if (!confirm(parent, T("teach_finish_exists").arg(chosen), T("teach_yes_replace"))) {
      return;
    }
    overwrite = true;
  }
  bridge->request(QStringLiteral("teach_finish"),
    QStringLiteral("%1|%2|%3|%4").arg(chosen, where,
    overwrite ? QStringLiteral("overwrite") : QString(), about->text().trimmed()));
}

}  // namespace barc_gui
