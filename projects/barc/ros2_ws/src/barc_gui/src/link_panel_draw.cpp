// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// LinkPanel painting: the first row, the options, the help line and the link
// line. The constructor, refreshes and texts are in link_panel.cpp.

#include "barc_gui/link_panel.hpp"

#include <QStandardItemModel>
#include <QString>

#include "barc_gui/link_port.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/status_look.hpp"
#include "barc_gui/texts.hpp"

namespace barc_gui
{

namespace
{

/// A device's signal as four bars and the number, to read it at a glance: four
/// bars and -47 dBm is very good, one bar and -85 dBm is poor. Zero is
/// "unknown" and nothing is painted. Four bars from -55 dBm, three from -65,
/// two from -75, one below.
QString signalText(int dbm)
{
  if (dbm == 0) {
    return QString();
  }
  const int bars = dbm >= -55 ? 4 : dbm >= -65 ? 3 : dbm >= -75 ? 2 : 1;
  static const QChar kBarStyle[] = {QChar(0x2582), QChar(0x2584), QChar(0x2586), QChar(0x2588)};
  QString s;
  for (int i = 0; i < 4; ++i) {
    s += i < bars ? kBarStyle[i] : QChar(0x2581);
  }
  return s + QStringLiteral(" %1 dBm").arg(dbm);
}

}  // namespace

void LinkPanel::drawPort()
{
  using P = PortState;
  auto * model = qobject_cast<QStandardItemModel *>(port_->model());
  for (int i = 0; i < port_->count(); ++i) {
    const auto p = static_cast<uint8_t>(port_->itemData(i).toInt());
    const int k = P::index(p);
    if (k < 0) {
      port_->setItemText(i, T("port_select"));
      continue;
    }
    port_->setItemText(i, portName(p));
    const bool available = has_port_ && port_state_.available[k];
    if (model != nullptr) {
      auto * item = model->item(i);
      if (item != nullptr) {
        item->setEnabled(available);
        item->setToolTip(available ? QString()
          : T("port_unavailable").arg(foreign_(port_state_.reason[k])));
      }
    }
  }
  // With a port set, the drop-down shows THE PUBLISHED one, not the clicked
  // one.
  if (port_state_.port != P::NONE) {
    const int i = port_->findData(static_cast<int>(port_state_.port));
    if (i >= 0 && port_->currentIndex() != i) {
      const bool before = port_->blockSignals(true);
      port_->setCurrentIndex(i);
      port_->blockSignals(before);
    }
  }
  const bool no_port = has_port_ && port_state_.phase == P::NO_PORT;
  port_->setEnabled(no_port);
  option_->setEnabled(no_port);
  // Rescanning only makes sense with a port chosen and none set; otherwise it
  // goes dim.
  rescan_->setEnabled(no_port && P::index(shownMode()) >= 0);
  worlds_->setEnabled(no_port);
  // Every branch sets its text, its tooltip and whether it can be pressed. A
  // branch that left the tooltip alone would keep the last one set: the Close
  // help would show over "Closing...", and a Close dimmed by motion would not
  // say why.
  const bool in_flight = pending_->isActive();
  if (!has_port_) {
    open_->setText(T("port_open"));
    open_->setToolTip(T("port_no_system_help"));
    open_->setEnabled(false);
  } else if (no_port) {
    open_->setText(T("port_open"));
    const int k = P::index(static_cast<uint8_t>(port_->currentData().toInt()));
    // Open only with a port chosen and available and, if an option was
    // chosen, with that option available. With no option chosen it always
    // works: link_manager resolves the default one.
    bool ok = (k >= 0) && port_state_.available[k];
    const QString op = option_->currentData().toString();
    if (ok && !op.isEmpty()) {
      ok = false;
      for (const auto & o : port_state_.options[k]) {
        if (o.value == op) {
          ok = o.available;
        }
      }
    }
    // Left unchosen, link_manager opens the default -- and with every entry of
    // the list in grey there is none it could open: WiFi with this computer
    // off the arm's network. The button goes dim and says why, with the
    // reason of the first entry, instead of letting it be pressed to read a
    // rejection.
    QString blocked;
    if (ok && op.isEmpty() && !port_state_.options[k].empty()) {
      bool any = false;
      for (const auto & o : port_state_.options[k]) {
        any = any || o.available;
      }
      if (!any) {
        ok = false;
        blocked = T("port_unavailable").arg(foreign_(port_state_.options[k].front().reason));
      }
    }
    if (in_flight) {
      open_->setToolTip(T("port_requested_help"));
    } else if (!blocked.isEmpty()) {
      open_->setToolTip(blocked);
    } else {
      open_->setToolTip(ok ? T("port_open_help") : T("port_open_choose"));
    }
    open_->setEnabled(ok && !in_flight);
  } else if (port_state_.phase == P::CLOSING) {
    open_->setText(T("port_closing"));
    open_->setToolTip(T("port_closing_help"));
    open_->setEnabled(false);
  } else {
    open_->setText(T("port_close"));
    // Connected and with something moving, link_manager rejects disconnect
    // ("stop first"): closing is not stopping. The button says so by going
    // dim, from what /system_state publishes, instead of letting it be pressed
    // to read a rejection, and the tooltip says what to do. Lost or failed
    // always closes: there is nothing ROS sees moving.
    const bool moving = port_state_.phase == P::CONNECTED && has_state_ &&
      last_state_.motion_active;
    if (in_flight) {
      open_->setToolTip(T("port_requested_help"));
    } else if (moving) {
      open_->setToolTip(T("port_close_moving"));
    } else if (port_state_.phase == P::CONNECTING) {
      open_->setToolTip(T("port_close_connecting_help"));
    } else {
      open_->setToolTip(T("port_close_help"));
    }
    open_->setEnabled(!moving && !in_flight);
  }
}

void LinkPanel::drawOptions()
{
  using P = PortState;
  const uint8_t m = shownMode();
  const int k = P::index(m);
  const PortSide * l = portSide(m);
  // With no port chosen there is no second row to show: the "choose" state is
  // a single row, and the rest appears once the operator has said through
  // what.
  const bool has_mode = (l != nullptr);
  e_option_->setVisible(has_mode);
  option_->setVisible(has_mode);
  rescan_->setVisible(has_mode);
  worlds_->setVisible(has_mode && l->folder);
  if (!has_mode) {
    help_->setVisible(false);
    return;
  }
  e_option_->setText(T(l->option));
  rescan_->setToolTip(T(l->rescan));

  // The list is rebuilt whole from what is published. Signals are blocked so
  // that filling it does not count as an operator choice. The first entry is
  // the "choose" row; which value it takes if left like that is said by the
  // help line, not by the entry.
  const bool before = option_->blockSignals(true);
  option_->clear();
  option_->addItem(T("port_select"), QString());
  if (has_port_) {
    for (const auto & o : port_state_.options[k]) {
      const QString signal_strength = signalText(o.signal_dbm);
      option_->addItem(
        signal_strength.isEmpty() ? o.text : o.text + QStringLiteral("   ") + signal_strength, o.value);
    }
  }
  // With a port set it shows the option it was opened with; without, the last
  // thing the operator chose for that port, if it still exists. The one with a
  // port set arrives already resolved: opened with the default, it is
  // "arm_world.sdf" and not "-- choose --", which would look like nothing.
  QString present;
  if (has_port_ && port_state_.port != P::NONE) {
    present = port_state_.active_option;
  } else {
    present = chosen_[k];
  }
  int i = present.isEmpty() ? 0 : option_->findData(present);
  if (i < 0 && has_port_ && port_state_.port != P::NONE) {
    // With the port set it shows what it was opened with even when that is
    // missing from the list: "(the first to answer)" on WiFi with nobody in
    // sight.
    option_->addItem(present, present);
    i = option_->count() - 1;
  }
  option_->setCurrentIndex(i >= 0 ? i : 0);
  option_->blockSignals(before);
  drawHelp();
}

void LinkPanel::drawHelp()
{
  using P = PortState;
  const uint8_t m = shownMode();
  const int k = P::index(m);
  if (portSide(m) == nullptr || k < 0) {
    help_->setVisible(false);
    return;
  }
  // The items stay as drawOptions built them; only their state and the
  // translated reason are set here. Entry 0 is the "-- choose --" row, and
  // an entry past the published list is the option the port was opened with.
  auto * model = qobject_cast<QStandardItemModel *>(option_->model());
  const int published = has_port_ ? static_cast<int>(port_state_.options[k].size()) : 0;
  if (model != nullptr) {
    for (int i = 1; i < option_->count() && i <= published; ++i) {
      const auto & o = port_state_.options[k][i - 1];
      auto * item = model->item(i);
      if (item != nullptr) {
        item->setEnabled(o.available);
        item->setToolTip(o.available ? QString()
          : T("port_unavailable").arg(foreign_(o.reason)));
      }
    }
  }

  const QString default_label = has_port_ ? port_state_.default_label[k] : QString();
  const bool no_port = has_port_ && port_state_.phase == P::NO_PORT;
  QString help = has_port_ ? foreign_(port_state_.help[k]) : QString();
  if (!default_label.isEmpty() && !help.contains(default_label)) {
    help = (help.isEmpty() ? QString() : help + QLatin1Char(' '))
      + T("option_unchosen").arg(default_label);
  }
  // The signal of what an empty choice opens, when it has one: on WiFi, this
  // computer's own link to the arm's access point. It is read before pressing
  // Open, with the list still on "-- select --", so it goes on the help line
  // too and not only inside the closed drop-down.
  if (has_port_ && !default_label.isEmpty()) {
    for (const auto & o : port_state_.options[k]) {
      if (o.value == default_label || o.text == default_label) {
        const QString signal_strength = signalText(o.signal_dbm);
        if (!signal_strength.isEmpty()) {
          help += QStringLiteral("   ") + signal_strength;
        }
        break;
      }
    }
  }
  help_->setText(help);
  help_->setVisible(no_port && !help.isEmpty());
}

void LinkPanel::drawLink()
{
  using P = PortState;
  const QString name = portName(port_state_.port);
  QString text;
  const char * sheet = kGrey;
  bool busy = false;
  bool help = false;
  if (!has_port_) {
    // Without /link_state nothing is known about the port: nobody publishes
    // it, which means the system is missing, not the arm.
    text = T("no_system");
    sheet = "color: #6c757d;";
  } else {
    switch (port_state_.phase) {
      case P::NO_PORT:
        text = T("link_no_port");
        sheet = kGrey;
        break;
      case P::CONNECTING:
        text = T("link_connecting").arg(name);
        sheet = kAmber;
        busy = true;
        break;
      case P::CONNECTED:
        if (!has_state_) {
          // Port open and /system_state cut: what is missing is the system
          // -- mode_manager restarting --, not the arm. Saying "no link" and
          // sending the operator to check Gazebo would be sending them after
          // something that has not gone.
          text = T("no_system");
          sheet = "color: #6c757d;";
        } else if (last_state_.link_ok) {
          text = T("link_ok_label");
          sheet = kGreen;
        } else {
          text = T("link_no");
          sheet = kRed;
          help = true;
        }
        break;
      case P::LINK_LOST:
        text = T("link_lost").arg(name);
        sheet = kRed;
        busy = true;
        help = true;
        break;
      case P::CLOSING:
        text = T("link_closing");
        sheet = kGrey;
        busy = true;
        break;
      case P::FAILED:
        text = T("link_failed").arg(name);
        sheet = kRed;
        help = true;
        break;
      default:
        break;
    }
  }
  link_->setText(text);
  link_->setStyleSheet(QLatin1String(sheet));

  QString detail = foreign_(port_state_.detail);
  if (port_state_.phase == P::LINK_LOST && port_state_.attempt > 0) {
    detail = T("link_attempt")
      .arg(static_cast<int>(port_state_.attempt))
      .arg(static_cast<int>(port_state_.max_attempts))
      + QStringLiteral(" · ") + detail;
  }
  detail_->setText(detail);
  detail_->setVisible(has_port_ && !detail.isEmpty());
  progress_->setVisible(busy);
  // Only when it is missing: permanent connection instructions are noise 99 %
  // of the time and stop being read for the 1 % that matters.
  how_->setText(howToConnect());
  how_->setVisible(has_port_ && help && !how_->text().isEmpty());
}

}  // namespace barc_gui
