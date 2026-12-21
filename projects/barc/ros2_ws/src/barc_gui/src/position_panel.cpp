// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// PositionPanel: the tip's position in the status column.

#include "barc_gui/position_panel.hpp"

#include <algorithm>
#include <cmath>

#include <QHBoxLayout>
#include <QLabel>
#include <QString>
#include <QVBoxLayout>

#include "barc_gui/fonts.hpp"
#include "barc_gui/status_look.hpp"
#include "barc_gui/texts.hpp"

namespace barc_gui
{

// ---------------------------------------------------------------- position
PositionPanel::PositionPanel()
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(2);

  // FOUR lines, all of them computed by mode_manager (/arm_position):
  //   MPos   the FLANGE (FCP) from the machine zero, which is the flange with
  //          every joint at zero: whatever tool is fitted.
  //   WPos0  the TCP from where the TCP is with every joint at zero.
  //   WPosN  the TCP from the active work zero, along its axes: what goals
  //          are written in and what the rest of the screen shows.
  //   BPos   the TCP from base_link: what TF, the logs and the routines use.
  // ALL ALIKE: the same font and colour for the four numbers and for the
  // four labels, so none reads as more important than another.
  // A selector between them would force remembering which one is set, and
  // the number reads just as well in every case -- which is exactly the
  // problem. Showing WPos also makes SET ZERO visible: it goes to zero in
  // front of whoever pressed it.
  auto row = [col](QLabel *& label, QLabel *& value, const QString & name) {
      auto * r = new QHBoxLayout();
      r->setSpacing(4);
      label = new QLabel(name);
      label->setStyleSheet(QStringLiteral("color: #888; font-size: 8pt;"));
      label->setMinimumWidth(40);
      value = new QLabel();
      value->setFont(mono(10));
      r->addWidget(label);
      r->addWidget(value, 1);
      col->addLayout(r);
    };
  // The names are set in retranslate(): two of them are words, not notation.
  // TOP DOWN: the active WPos, the one worked in; the TCP origin; then the
  // machine's and the base's, which are for checking.
  row(e_work_, work_, QStringLiteral("WPos"));
  row(e_work0_, work0_, QString());
  row(e_machine_, line_, QString());
  row(e_base_, base_, QString());

  // Under which frame and in which system the numbers above are read.
  // Informative: the motion menu chooses it, and here it is only stated.
  mode_ = new QLabel();
  mode_->setStyleSheet(QLatin1String(kGreySmall));
  col->addWidget(mode_);

  note_ = new QLabel();
  note_->setStyleSheet(QLatin1String(kGreySmall));
  col->addWidget(note_);

  retranslate();
}

void PositionPanel::setMode(bool relative, CoordSystem coord_system)
{
  relative_ = relative;
  coord_system_ = coord_system;
  present(last_reading_);
}

QString PositionPanel::compose(double x, double y, double z) const
{
  // In and out in mm and degrees.
  const double degrees = 180.0 / M_PI;
  if (coord_system_ == CoordSystem::Cylindrical) {
    return QStringLiteral("rho %1  phi %2  Z %3")
           .arg(std::hypot(x, y), 7, 'f', 1)
           .arg(std::atan2(y, x) * degrees, 7, 'f', 1)
           .arg(z, 7, 'f', 1);
  }
  if (coord_system_ == CoordSystem::Spherical) {
    return QStringLiteral("r %1  theta %2  phi %3")
           .arg(std::sqrt(x * x + y * y + z * z), 7, 'f', 1)
           .arg(std::atan2(std::hypot(x, y), z) * degrees, 7, 'f', 1)
           .arg(std::atan2(y, x) * degrees, 7, 'f', 1);
  }
  return QStringLiteral("X %1  Y %2  Z %3")
         .arg(x, 7, 'f', 1).arg(y, 7, 'f', 1).arg(z, 7, 'f', 1);
}

QString PositionPanel::present(const TcpReading & tcp)
{
  last_reading_ = tcp;

  // The mode label is ALWAYS painted, with or without a reading: it says under
  // which convention the numbers will be read when they arrive, and that does
  // not depend on their having arrived.
  const QString which = relative_ ? T("coord_relative") : T("coord_absolute");
  QString sys_text;
  switch (coord_system_) {
    case CoordSystem::Cylindrical: sys_text = T("sys_cylindrical"); break;
    case CoordSystem::Spherical: sys_text = T("sys_spherical"); break;
    default: sys_text = T("sys_cartesian"); break;
  }
  mode_->setText(QStringLiteral("%1 · %2").arg(which, sys_text));

  if (!tcp.valid) {
    line_->setText(T("no_data"));
    work0_->setText(T("no_data"));
    work_->setText(T("no_data"));
    base_->setText(T("no_data"));
    note_->setText(T("no_transform"));
    return T("no_data");
  }

  // MPos is the FLANGE from the MACHINE ZERO (the flange with every joint at
  // zero): it does not depend on the tool.
  line_->setText(compose(tcp.mpos.x, tcp.mpos.y, tcp.mpos.z));
  work0_->setText(compose(tcp.wpos0.x, tcp.wpos0.y, tcp.wpos0.z));
  base_->setText(compose(tcp.bpos.x, tcp.bpos.y, tcp.bpos.z));
  note_->setText(T("pos_note")
    .arg(tcp.tool.isEmpty() ? T("pos_no_tool") : tcp.tool,
    tcp.space == 0 ? T("space_absolute") :
    tcp.space == 4 ? T("coord_machine") :
    tcp.space == 5 ? T("coord_base") : T("space_relative").arg(tcp.space)));

  if (tcp.wpos_valid) {
    const QString work = compose(tcp.wpos.x, tcp.wpos.y, tcp.wpos.z);
    work_->setText(work);
    return work;
  }
  // With no zero set, three zeros are not shown: it says there is no zero.
  // Three zeros are a position, and a false position is worse than a gap.
  work_->setText(T("no_zero_set"));
  return T("no_zero_set");
}

void PositionPanel::retranslate()
{
  setTitle(T("group_position"));
  e_machine_->setText(T("coord_machine"));
  e_work0_->setText(T("coord_origin_tcp"));
  e_base_->setText(T("coord_base"));
  // ONE WIDTH FOR THE FOUR NAMES, the widest one's in this language, so the
  // four rows of numbers start in the same column and read as a table.
  int widest = 0;
  for (auto * l : {e_machine_, e_work0_, e_work_, e_base_}) {
    widest = std::max(widest, l->fontMetrics().horizontalAdvance(l->text()));
  }
  for (auto * l : {e_machine_, e_work0_, e_work_, e_base_}) {
    l->setFixedWidth(widest + 6);
  }
  // What each line measures, on hover: the label stays short.
  e_work0_->setToolTip(T("wpos0_help"));
  work0_->setToolTip(T("wpos0_help"));
  e_machine_->setToolTip(T("mpos_help"));
  line_->setToolTip(T("mpos_help"));
  e_work_->setToolTip(T("wpos_help"));
  work_->setToolTip(T("wpos_help"));
  e_base_->setToolTip(T("bpos_help"));
  base_->setToolTip(T("bpos_help"));
  present(last_reading_);
}

}  // namespace barc_gui
