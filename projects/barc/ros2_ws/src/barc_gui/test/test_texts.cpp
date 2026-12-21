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
  // The table holds exactly this many keys: one per text the window shows,
  // counted once (a key has both languages). If the number drops, a key was
  // lost; if it rises, one was added, and the number is updated with it, on
  // purpose, so that a key never appears or disappears unnoticed.
  //
  // The keys cover the window's own texts: the menus (File, Utilities, Help,
  // About), the Status tab (position, joints, encoders and their zero, the
  // drivers and control-mode boxes behind Advanced, the nodes, the alarms and
  // one name per cause), the link panel (port selector, link phases, the NO_PORT,
  // DISCONNECTED and DISABLED modes, the drives strip), one 3D view label per
  // phase, the Motion tab, the Routines tab (Library, Teach and the run panel,
  // with its live signals and variables, and a reason for every button it can
  // leave disabled), the Tool tab, the pad map, and the window's own commands
  // (/status, /pad, /help). The window has no jog stick, so there are no keys
  // for one. The commands' summaries and topic titles are not here: they live
  // in barc_input_router's commands.yaml.
  EXPECT_EQ(barc_gui::table().size(), 655u);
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
