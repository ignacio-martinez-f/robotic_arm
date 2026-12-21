// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A label that shows a few lines of free text, cut with an ellipsis. Header-only:
// the class is small and every member is defined in the class body.

#ifndef BARC_GUI__CLAMPED_LABEL_HPP_
#define BARC_GUI__CLAMPED_LABEL_HPP_

#include <algorithm>

#include <QLabel>
#include <QResizeEvent>
#include <QString>
#include <QStringList>
#include <QTextLayout>

#include "barc_gui/wrapped_tip.hpp"

namespace barc_gui
{

/// A label that shows at most a few lines of its text, the last one cut with
/// an ellipsis, and the whole of it on hover.
/**
 * A routine's description is free text written by hand, and one long enough
 * would push the steps table off the tab. Laid out again on every resize,
 * since how much fits depends on the width.
 */
class ClampedLabel : public QLabel
{
public:
  /// A label that shows at most `lines` lines (a count, not pixels).
  explicit ClampedLabel(int lines)
  : lines_(lines) {setWordWrap(false);}

  /// Sets the whole text: shown cut to the lines that fit, and wrapped in the
  /// tooltip. Called when the routine on show changes.
  void setFullText(const QString & text)
  {
    full_ = text;
    setToolTip(text.isEmpty() ? QString() : wrapped(text));
    relayout();
  }

protected:
  /// Cuts the text again for the new width.
  void resizeEvent(QResizeEvent * event) override
  {
    QLabel::resizeEvent(event);
    relayout();
  }

private:
  /// Lays the full text out at the current width and shows the first `lines_`
  /// lines, the last elided when there is more.
  void relayout()
  {
    const int width = std::max(contentsRect().width(), 40);
    QTextLayout layout(full_, font());
    layout.beginLayout();
    QStringList shown;
    bool cut = false;
    for (;;) {
      QTextLine line = layout.createLine();
      if (!line.isValid()) {
        break;
      }
      line.setLineWidth(width);
      if (shown.size() == lines_) {
        cut = true;
        break;
      }
      shown << full_.mid(line.textStart(), line.textLength()).trimmed();
    }
    layout.endLayout();
    if (cut && !shown.isEmpty()) {
      // The rest of the text goes after the last line shown, so the ellipsis
      // lands where the text really goes on, not at a word that happened to
      // end the line.
      const int start = full_.indexOf(shown.last());
      shown.last() = fontMetrics().elidedText(
        full_.mid(start < 0 ? 0 : start).simplified(), Qt::ElideRight, width);
    }
    QLabel::setText(shown.join(QStringLiteral("\n")));
  }

  /// The most lines shown.
  int lines_;
  /// The whole text, as given to setFullText().
  QString full_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__CLAMPED_LABEL_HPP_
