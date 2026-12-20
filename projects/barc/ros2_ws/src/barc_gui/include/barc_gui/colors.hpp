// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The colours of the three axes, in one place.
//
// They are the ones RViz uses for the frame triad: the operator looks at the
// arm and then at the screen, and if X is red in the 3D view and black in the
// panel, every glance needs a translation in the head. They live here, and not
// in any one panel, because several places use them -- the coordinate
// readouts, the jog pad and the goal grid -- and every copy of a colour is a
// chance for one of them to fall out of step.

#ifndef BARC_GUI__COLORS_HPP_
#define BARC_GUI__COLORS_HPP_

namespace barc_gui
{

/// X, Y, Z. In the usual order, so the axis number can be used as the index.
inline const char * const kAxisColor[3] = {"#c0392b", "#27823b", "#2b6cb0"};

}  // namespace barc_gui

#endif  // BARC_GUI__COLORS_HPP_
