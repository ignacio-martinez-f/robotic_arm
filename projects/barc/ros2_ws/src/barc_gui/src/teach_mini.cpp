// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// TeachMini, the box over the 3D view; the whole class is here.

#include "barc_gui/teach_mini.hpp"
#include "barc_gui/teach_ask.hpp"

#include <QEvent>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QPaintEvent>
#include <QPainter>
#include <QPushButton>
#include <QShowEvent>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWidget>

#include "barc_gui/texts.hpp"

namespace barc_gui
{

namespace
{

using Sys = barc_interfaces::msg::SystemState;

// The view's own toggles (TF tree, TCP axes) take a strip at its top: the box
// goes under it.
constexpr int kViewStrip = 34;
constexpr int kMargin = 8;
// As opaque as the pad map's box, for the same reason: the arm shows through.
constexpr double kBoxOpacity = 0.6;

}  // namespace

// --------------------------------------------------------------- TeachMini
TeachMini::TeachMini(Bridge * bridge, QWidget * parent)
: QFrame(parent, Qt::Tool | Qt::FramelessWindowHint), bridge_(bridge)
{
  setAttribute(Qt::WA_ShowWithoutActivating);
  setAttribute(Qt::WA_TranslucentBackground);
  setFocusPolicy(Qt::NoFocus);
  setFrameShape(QFrame::NoFrame);

  auto * out = new QVBoxLayout(this);
  out->setContentsMargins(6, 6, 6, 6);
  out->setSpacing(4);

  // Where the cursor is, and the two arrows that move it.
  auto * top = new QHBoxLayout();
  top->setSpacing(2);
  dot_ = new QLabel();
  dot_->setTextFormat(Qt::RichText);
  top->addWidget(dot_);
  auto arrow = [this, top](const char * text, const char * action) {
      auto * b = new QToolButton();
      b->setText(QString::fromUtf8(text));
      b->setAutoRaise(true);
      b->setFocusPolicy(Qt::NoFocus);
      const QString a = QString::fromLatin1(action);
      connect(b, &QToolButton::clicked, this, [this, a]() {bridge_->request(a);});
      return b;
    };
  prev_ = arrow("‹", "teach_cursor_prev");
  top->addWidget(prev_);
  cursor_ = new QLabel();
  cursor_->setAlignment(Qt::AlignCenter);
  top->addWidget(cursor_, 1);
  next_ = arrow("›", "teach_cursor_next");
  top->addWidget(next_);
  out->addLayout(top);

  // One under the other: the box stays narrow, against the left column.
  auto button = [this, out]() {
      auto * b = new QPushButton();
      b->setFocusPolicy(Qt::NoFocus);
      out->addWidget(b);
      return b;
    };
  save_ = button();
  connect(save_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("teach_save"));});
  reteach_ = button();
  connect(reteach_, &QPushButton::clicked, this, [this]() {
      if (teach_) {
        TeachAsk::reteach(this, bridge_, *teach_);
      }
    });
  goto_ = button();
  connect(goto_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("teach_goto"));});
  tool_ = button();
  connect(tool_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("teach_tool"));});
  delete_ = button();
  connect(delete_, &QPushButton::clicked, this, [this]() {
      if (teach_) {
        TeachAsk::remove(this, bridge_, *teach_);
      }
    });

  connect(bridge_, &Bridge::teachChanged, this, &TeachMini::onTeach);
  retranslate();
}

void TeachMini::anchorTo(QWidget * view)
{
  view_ = view;
  view_->installEventFilter(this);
  view_->window()->installEventFilter(this);
  place();
}

bool TeachMini::eventFilter(QObject * watched, QEvent * event)
{
  const auto type = event->type();
  if (type == QEvent::Move || type == QEvent::Resize || type == QEvent::Show ||
    type == QEvent::WindowStateChange)
  {
    place();
  }
  return QFrame::eventFilter(watched, event);
}

void TeachMini::showEvent(QShowEvent * event)
{
  QFrame::showEvent(event);
  place();
}

void TeachMini::paintEvent(QPaintEvent *)
{
  QPainter p(this);
  QColor back = palette().color(QPalette::Window);
  back.setAlphaF(kBoxOpacity);
  p.setPen(QPen(QColor(0x88, 0x88, 0x88), 1));
  p.setBrush(back);
  p.drawRect(QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5));
}

void TeachMini::place()
{
  if (view_ == nullptr || !view_->isVisible()) {
    return;
  }
  adjustSize();
  const QPoint corner = view_->mapToGlobal(QPoint(0, 0));
  move(corner.x() + kMargin, corner.y() + kViewStrip + kMargin);
}

void TeachMini::setWanted(bool wanted)
{
  wanted_ = wanted;
  sync();
}

void TeachMini::refresh(const Sys & state)
{
  state_ = state;
  has_state_ = true;
  sync();
}

void TeachMini::onTeach(State::ConstSharedPtr teach)
{
  teach_ = teach;
  sync();
}

void TeachMini::sync()
{
  const bool active = teach_ && teach_->active;
  // In sight only with a session to go on with. Paused, it stays: it is how
  // the operator at the jog tab sees that the session is waiting.
  setVisible(wanted_ && active);
  if (!active) {
    return;
  }
  const bool paused = TeachAsk::paused(teach_.get(), has_state_, state_);
  const bool teaching = !paused;
  const int count = static_cast<int>(teach_->steps.size());
  const bool on_step = teach_->cursor >= 0 && teach_->cursor < count;

  dot_->setText(paused ? QStringLiteral("<span style='color:#c0392b'>○</span>")
                       : QStringLiteral("<span style='color:#e0201a'>●</span>"));
  cursor_->setText(on_step ?
    T("mini_cursor").arg(teach_->cursor + 1).arg(count).arg(TeachAsk::cursorName(*teach_)) :
    T("mini_empty"));
  prev_->setEnabled(on_step && teach_->cursor > 0);
  next_->setEnabled(on_step && teach_->cursor < count - 1);
  save_->setEnabled(teaching);
  tool_->setEnabled(teaching);
  reteach_->setEnabled(teaching && TeachAsk::cursorOnPoint(*teach_));
  goto_->setEnabled(teaching && TeachAsk::cursorOnPoint(*teach_));
  delete_->setEnabled(on_step);
  place();
}

void TeachMini::retranslate()
{
  save_->setText(QString::fromUtf8("＋ ") + T("teach_save"));
  reteach_->setText(QString::fromUtf8("⟳ ") + T("teach_reteach"));
  goto_->setText(QString::fromUtf8("➜ ") + T("teach_goto"));
  tool_->setText(QString::fromUtf8("⚙ ") + T("teach_tool"));
  delete_->setText(QString::fromUtf8("✕ ") + T("teach_delete"));
  sync();
}

}  // namespace barc_gui
