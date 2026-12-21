// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// NodesPanel: which nodes are alive, from their heartbeats.

#include "barc_gui/nodes_panel.hpp"

#include <algorithm>
#include <functional>
#include <utility>

#include <QLabel>
#include <QString>
#include <QStringList>
#include <QVBoxLayout>

#include <barc_interfaces/msg/heartbeat.hpp>

#include "barc_gui/fonts.hpp"
#include "barc_gui/status_look.hpp"
#include "barc_gui/texts.hpp"

namespace barc_gui
{

namespace
{

/// The text key and colour of a running node's state (busy, degraded or ok).
void nodeStatus(uint8_t state, QString * key, QString * color)
{
  using NodeHeartbeat = barc_interfaces::msg::Heartbeat;
  switch (state) {
    case NodeHeartbeat::STATUS_BUSY:
      *key = QStringLiteral("node_busy"); *color = QStringLiteral("#1d4e89"); return;
    case NodeHeartbeat::STATUS_DEGRADED:
      *key = QStringLiteral("node_degraded"); *color = QStringLiteral("#a06000"); return;
    default:
      *key = QStringLiteral("node_ok"); *color = QStringLiteral("#2d6a4f"); return;
  }
}

}  // namespace

// ------------------------------------------------------------------- nodes
NodesPanel::NodesPanel(std::function<QString(const QString &)> foreign)
: foreign_(std::move(foreign))
{
  lines_ = new QLabel();
  lines_->setFont(mono(8));
  lines_->setTextFormat(Qt::RichText);
  auto * col = new QVBoxLayout(this);
  col->setSpacing(2);
  col->addWidget(lines_);
  retranslate();
}

void NodesPanel::refresh(const NodeReadings & nodes)
{
  latest_ = nodes;
  draw();
}

void NodesPanel::draw()
{
  if (latest_.isEmpty()) {
    lines_->setText(T("no_data"));
    return;
  }
  // FOUR GROUPS, each by name: the nodes running; the ones starting, already
  // in the ROS graph with no heartbeat yet, in yellow; the core nodes that
  // were running and went quiet, DOWN in red, since the system cannot work
  // without them; and the rest, inactive, in grey. A node that comes up --
  // the pad, switched on from Utilities -- goes from grey to yellow to the
  // first group, and back down when it stops: the list says at a glance
  // what is running now and what is on its way.
  auto rank = [](const NodeReading & n) {
      if (n.alive) {
        return 0;
      }
      if (n.starting) {
        return 1;
      }
      return (n.core && n.heard) ? 2 : 3;
    };
  NodeReadings order = latest_;
  std::stable_sort(order.begin(), order.end(),
    [&rank](const NodeReading & a, const NodeReading & b) {
      if (rank(a) != rank(b)) {
        return rank(a) < rank(b);
      }
      return a.name < b.name;
    });
  QStringList out;
  for (const auto & n : order) {
    QString key, color;
    QString name = escapeHtml(n.name);
    switch (rank(n)) {
      case 0:
        nodeStatus(n.state, &key, &color);
        break;
      case 1:
        key = QStringLiteral("node_starting");
        color = QStringLiteral("#b8860b");
        break;
      case 2:
        key = QStringLiteral("node_down");
        color = QStringLiteral("#a4161a");
        break;
      default:
        key = QStringLiteral("node_absent");
        color = QStringLiteral("#999999");
        name = QStringLiteral("<span style='color:#999999'>%1</span>").arg(name);
        break;
    }
    QString line = QStringLiteral("%1 <span style='color:%2'>%3</span>")
      .arg(name, color, T(key));
    if (n.alive && !n.detail.isEmpty()) {
      line += QStringLiteral(" <span style='color:#888'>%1</span>")
        .arg(escapeHtml(foreign_(n.detail)));
    }
    out << line;
  }
  lines_->setText(out.join(QStringLiteral("<br>")));
}

void NodesPanel::retranslate()
{
  setTitle(T("group_nodes"));
  draw();
}

}  // namespace barc_gui
