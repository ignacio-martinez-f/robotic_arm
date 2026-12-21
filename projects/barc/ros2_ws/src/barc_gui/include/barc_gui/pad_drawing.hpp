// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What pad_canvas.cpp and pad_map.cpp share: the drawing's size, the box's
// opacity and outline colour, and the canonical axis indices.

#ifndef BARC_GUI__PAD_DRAWING_HPP_
#define BARC_GUI__PAD_DRAWING_HPP_

#include <QColor>

namespace barc_gui
{

// The drawing is laid out on a fixed canvas and scaled to the widget: the
// left column of labels, the pad in the middle, the right column. The pad is
// small and the words large on purpose: the box is read from where the arm
// is being watched, and what matters in it is what each control does.
constexpr double kWidth = 1034.0;

constexpr double kHeight = 412.0;

// How opaque the box's background is. The box sits on the 3D view, and at
// six tenths the arm behind it is seen through it; the words and the
// drawing stay fully opaque.
constexpr double kBoxOpacity = 0.6;

const QColor kBodyLine(0x88, 0x88, 0x88);

// The indices in the canonical order: gamepad_driver reads every pad through
// its layout (barc_gamepad_driver/layouts.py) and republishes it in this order
// on /gamepad_driver/joy, so this file never knows which pad is plugged in.
constexpr int kAxisLX = 0, kAxisLY = 1, kAxisRX = 2, kAxisRY = 3;
constexpr int kAxisR2 = 4, kAxisL2 = 5, kAxisPadX = 6, kAxisPadY = 7;

}  // namespace barc_gui

#endif  // BARC_GUI__PAD_DRAWING_HPP_
