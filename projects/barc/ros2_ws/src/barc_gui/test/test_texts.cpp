// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The text table: complete, and with its placeholders in order.
//
// WHAT IT GUARDS
//   Both languages for every key, the same placeholders in each, and the
//   placeholders filled by position: they are %1, %2 because that is what
//   QString::arg() understands. A wrong placeholder does not break at compile
//   time; it breaks when substituted, in one language, in front of whoever
//   chose it.

#include <gtest/gtest.h>

#include <QCoreApplication>

#include "barc_gui/texts.hpp"

using barc_gui::Language;
using barc_gui::T;

TEST(Texts, the_table_is_complete)
{
  auto problems = barc_gui::check();
  for (const auto & p : problems) {
    ADD_FAILURE() << p;
  }
  EXPECT_TRUE(problems.empty());
}

TEST(Texts, key_count_is_exact)
{
  // The exact count of keys. If it drops, a key was lost; if it rises, one
  // was added on purpose and the number is updated with it. +10 for the
  // position panel: what MPos, the TCP origin, WPos and BPos measure, their
  // names, and the surface-normal box. +1 for the repository in About. +1 for
  // the name of the pad on the pad map. +8 for an external tool in the Tool
  // tab: its node, its readings, a result with values, simulated or real,
  // and what fitting it starts (in the library and in the mount question).
  // +12 for /help: its header, a topic line and the console's, the console
  // help, a topic's heading and its list line, the usage, summary and example
  // of one command, what a word finds, nothing found, and an unreadable
  // catalogue (the summaries and topic titles themselves are in
  // barc_input_router's commands.yaml, not here).
  //
  // 316 keys: the window's own and its Extras menu (the Gazebo window and
  // the pad), the link panel (the NO_PORT and DISCONNECTED
  // modes, the selector rows, the link phases), one view label per phase, one
  // alarm cause name per code, one Open/Close tooltip per branch, and the
  // Routines tab with its Library and Teach sub-tabs, its run panel and a
  // reason for every button it can leave disabled, and the window's own
  // commands (/status, /pad, /help), and the File and Help menus. The window has
  // no jog stick, so its keys are not in the table.
  // 2026-11-27: + the DISABLED mode, the drives strip's four words, its tooltip
  // and its confirmation (8).
  // 2026-11-29, arm_interfaces contract 2 (33): the strip's tooltip after a
  // driver changed by hand; the firmware line, why the arm cannot be armed
  // and one name per check of the arming checklist (7); the encoder column
  // and its "Set zero" (value, help, button, its help, three reasons it is
  // dim, the question); the Drivers panel behind Advanced (title, note, box
  // help, three reasons it is dim, the by-hand line, the two questions); the
  // "real arm only" reason both share (32: the two orders go through the
  // door, which says itself when a service is not answering).
  // 2026-12-01, arm_interfaces contract 3 (22): each joint's control mode in
  // the Joints box (open, closed, closed running open, two helps), and the
  // Control mode box behind Advanced (title, note, box help, Apply and its
  // help, the board's line with its four forms, the joints running open,
  // three reasons it is dim of its own -- armed and moving are the zero's
  // and the drivers' --, "none" and the question with its title).
  // 2026-12-01, one button for everything (8): "Desenergizar todos" with its
  // help, its reason to be dim and its question with title; the Control mode
  // box's toggle, its two labels and its help.
  // The same day, energised is not armed (+1): "Energizar todos" and its
  // question (its "none on" reason gone: the button rotates).
  // main, 2026-12-01: the Tool tab's "Saved" heading (+1).
  // routine-logic stage 5, 2026-12-04 (+7): the live signals and variables in
  // the running panel -- three column heads, three kinds, the unknown's help.
  EXPECT_EQ(barc_gui::table().size(), 653u);
}

TEST(Texts, changing_language_changes_the_text)
{
  barc_gui::t().change(Language::ES);
  const QString es = T("group_mode");
  barc_gui::t().change(Language::EN);
  const QString en = T("group_mode");
  EXPECT_NE(es, en);
  EXPECT_EQ(es, QStringLiteral("Modo"));
  EXPECT_EQ(en, QStringLiteral("Mode"));
  barc_gui::t().change(Language::ES);
}

TEST(Texts, a_name_is_not_translated)
{
  // BARC is a name: a translated name is another name.
  barc_gui::t().change(Language::ES);
  const QString es = T("title_sim");
  barc_gui::t().change(Language::EN);
  EXPECT_EQ(es, T("title_sim"));
  EXPECT_EQ(es, QStringLiteral("BARC Sim"));
  barc_gui::t().change(Language::ES);
}

TEST(Texts, a_missing_key_shows)
{
  // Painted as <key?> on purpose: an empty label is a gap nobody notices
  // until they ask what it is for.
  EXPECT_EQ(T("no_such_key"), QStringLiteral("<no_such_key?>"));
}

TEST(Texts, placeholders_fill_by_position)
{
  // Placeholders are %1, %2, not named ones: a named placeholder left in a
  // text would come out literally here.
  barc_gui::t().change(Language::ES);
  const QString line = T("allowed").arg(QStringLiteral("jog, metas"));
  EXPECT_EQ(line, QStringLiteral("Permitido ahora mismo: jog, metas"));
  EXPECT_FALSE(line.contains('{'));
  EXPECT_FALSE(line.contains('%'));
}

TEST(Texts, two_placeholders_keep_their_order)
{
  barc_gui::t().change(Language::ES);
  const QString line = T("log_rejected")
    .arg(QStringLiteral("jog"))
    .arg(QStringLiteral("no permitido"));
  EXPECT_EQ(line, QStringLiteral("jog: no permitido"));
}

TEST(Texts, an_invented_language_changes_nothing)
{
  barc_gui::t().change(Language::ES);
  EXPECT_FALSE(barc_gui::t().change(QStringLiteral("klingon")));
  EXPECT_EQ(barc_gui::t().language(), Language::ES);
}

TEST(Texts, same_language_is_not_a_change)
{
  // The window repaints when this returns true; always returning true would
  // repaint needlessly on every menu click.
  barc_gui::t().change(Language::ES);
  EXPECT_FALSE(barc_gui::t().change(QStringLiteral("es")));
  EXPECT_TRUE(barc_gui::t().change(QStringLiteral("en")));
  barc_gui::t().change(Language::ES);
}

int main(int argc, char ** argv)
{
  // QStringLiteral and Qt's regular expressions do not need an application,
  // but having one avoids surprises if something that does need it is tested.
  QCoreApplication app(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
