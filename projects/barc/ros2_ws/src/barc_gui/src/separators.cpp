// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The two rules declared in separators.hpp.

#include "barc_gui/separators.hpp"

namespace barc_gui
{

/// A vertical rule to separate two groups on the same row.
QFrame * vRule()
{
  auto * rule = new QFrame();
  rule->setFrameShape(QFrame::VLine);
  rule->setFrameShadow(QFrame::Plain);
  rule->setStyleSheet(QStringLiteral("color: #999;"));
  return rule;
}

/// A horizontal rule, to split a group into its two halves.
QFrame * hRule()
{
  auto * rule = new QFrame();
  rule->setFrameShape(QFrame::HLine);
  rule->setFrameShadow(QFrame::Plain);
  rule->setStyleSheet(QStringLiteral("color: #ccc;"));
  return rule;
}

}  // namespace barc_gui
