// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The pad map's leaders can be followed by eye.
//
// WHY THIS TEST EXISTS
//   The leaders run from each label to its control along lanes routed by
//   hand (kRoutes in pad_map.cpp). Moving one control, or one label's row, can
//   make two lanes touch or a lane cross a key that is not its own, and then
//   a word reads as another key's -- which is how X and B got mixed up with
//   single straight leaders. Nothing else would notice: it compiles and it
//   draws.
//
// WHAT IT CHECKS
//   Every labelled control has a leader that starts at its column, on its
//   label's row, and ends on its own outline; every stretch is horizontal,
//   vertical or at 45 degrees; no two leaders come closer than kGap; and no
//   leader comes closer than kClear to a control that is not its own.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include <QLineF>
#include <QPointF>
#include <QRectF>
#include <QString>

#include "barc_gui/pad_map.hpp"

namespace
{

constexpr double kGap = 12.0;      // between two leaders
constexpr double kClear = 8.0;     // between a leader and another control
constexpr double kLeftStart = 251.0;
constexpr double kRightStart = 749.0;

double pointToSegment(const QPointF & p, const QPointF & a, const QPointF & b)
{
  const QPointF d = b - a;
  const double len2 = d.x() * d.x() + d.y() * d.y();
  double t = len2 > 0.0 ? ((p.x() - a.x()) * d.x() + (p.y() - a.y()) * d.y()) / len2 : 0.0;
  t = std::clamp(t, 0.0, 1.0);
  const QPointF q = a + t * d;
  return std::hypot(p.x() - q.x(), p.y() - q.y());
}

double segmentToSegment(const QPointF & a, const QPointF & b, const QPointF & c, const QPointF & d)
{
  QPointF at;
  if (QLineF(a, b).intersects(QLineF(c, d), &at) == QLineF::BoundedIntersection) {
    return 0.0;
  }
  return std::min({pointToSegment(a, c, d), pointToSegment(b, c, d),
      pointToSegment(c, a, b), pointToSegment(d, a, b)});
}

/// Points around a control's outline.
QVector<QPointF> outline(const barc_gui::PadControlShape & c)
{
  QVector<QPointF> pts;
  const QRectF & r = c.rect;
  for (int i = 0; i < 72; ++i) {
    const double t = i * 2.0 * M_PI / 72.0;
    if (c.round) {
      pts.push_back(QPointF(r.center().x() + r.width() / 2.0 * std::cos(t),
        r.center().y() + r.height() / 2.0 * std::sin(t)));
    }
  }
  if (!c.round) {
    for (int i = 0; i <= 20; ++i) {
      const double f = i / 20.0;
      pts.push_back(QPointF(r.left() + f * r.width(), r.top()));
      pts.push_back(QPointF(r.left() + f * r.width(), r.bottom()));
      pts.push_back(QPointF(r.left(), r.top() + f * r.height()));
      pts.push_back(QPointF(r.right(), r.top() + f * r.height()));
    }
  }
  return pts;
}

double distanceToPath(const QPointF & p, const QVector<QPointF> & path)
{
  double best = 1e9;
  for (int i = 1; i < path.size(); ++i) {
    best = std::min(best, pointToSegment(p, path[i - 1], path[i]));
  }
  return best;
}

}  // namespace

TEST(PadMap, every_labelled_control_has_a_leader_from_its_row)
{
  const auto leaders = barc_gui::padLeaders();
  for (const auto & c : barc_gui::padControls()) {
    if (!c.labelled) {
      continue;
    }
    const auto it = std::find_if(leaders.begin(), leaders.end(),
        [&](const barc_gui::PadLeader & l) {return l.control == c.control;});
    ASSERT_NE(it, leaders.end()) << c.control.toStdString();
    ASSERT_GE(it->path.size(), 2);
    const QPointF start = it->path.front();
    EXPECT_DOUBLE_EQ(start.x(), it->side < 0 ? kLeftStart : kRightStart)
      << c.control.toStdString();
    EXPECT_DOUBLE_EQ(start.y(), it->label_y) << c.control.toStdString();
    // It ends on its control's outline, not short of it nor inside it.
    double best = 1e9;
    for (const auto & q : outline(c)) {
      best = std::min(best, std::hypot(q.x() - it->path.back().x(),
        q.y() - it->path.back().y()));
    }
    EXPECT_LT(best, 2.0) << c.control.toStdString();
  }
}

TEST(PadMap, leaders_run_straight_or_at_45_degrees)
{
  for (const auto & l : barc_gui::padLeaders()) {
    for (int i = 1; i < l.path.size(); ++i) {
      const QPointF d = l.path[i] - l.path[i - 1];
      const double deg = std::fmod(std::fabs(std::atan2(d.y(), d.x()) * 180.0 / M_PI), 45.0);
      EXPECT_LT(std::min(deg, 45.0 - deg), 0.5)
        << l.control.toStdString() << " stretch " << i;
    }
  }
}

TEST(PadMap, leaders_do_not_touch)
{
  const auto leaders = barc_gui::padLeaders();
  for (int i = 0; i < leaders.size(); ++i) {
    for (int j = i + 1; j < leaders.size(); ++j) {
      double best = 1e9;
      const auto & a = leaders[i].path;
      const auto & b = leaders[j].path;
      for (int m = 1; m < a.size(); ++m) {
        for (int n = 1; n < b.size(); ++n) {
          best = std::min(best, segmentToSegment(a[m - 1], a[m], b[n - 1], b[n]));
        }
      }
      EXPECT_GE(best, kGap) << leaders[i].control.toStdString() << " and "
                            << leaders[j].control.toStdString();
    }
  }
}

TEST(PadMap, leaders_keep_clear_of_other_controls)
{
  const auto controls = barc_gui::padControls();
  for (const auto & l : barc_gui::padLeaders()) {
    for (const auto & c : controls) {
      if (c.control == l.control) {
        continue;
      }
      double best = 1e9;
      for (const auto & q : outline(c)) {
        best = std::min(best, distanceToPath(q, l.path));
      }
      EXPECT_GE(best, kClear) << l.control.toStdString() << " passes "
                              << c.control.toStdString();
    }
  }
}
