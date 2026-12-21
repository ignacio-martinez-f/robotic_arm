// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The command catalogue as this window reads it, and its `gui` section
// against what the window really answers.
//
// WHAT IT GUARDS
//   - barc_input_router's commands.yaml loads with yaml-cpp and every entry
//     the window shows (door and gui) has its usage, a known group and a
//     summary in both languages: a gap would paint an empty help line.
//   - The `gui` section and Window::localCommand name the same commands, both
//     ways: a `/` command the window answers and /help does not list is
//     hidden; one /help lists and the window does not answer is a lie.
//     barc_input_router's test_commands does the same for the door.
//
// IT READS THE REAL SOURCES
//   CMake passes the directory of this package and the catalogue's path in
//   the source tree, as test_keys does, so nothing here goes stale.

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <regex>
#include <set>
#include <sstream>
#include <string>

#include <QCoreApplication>

#include "barc_gui/commands.hpp"
#include "barc_gui/texts.hpp"

using barc_gui::CommandCatalog;
using barc_gui::Language;

namespace
{

CommandCatalog loaded()
{
  CommandCatalog c;
  EXPECT_TRUE(c.load(CATALOGUE)) << c.error().toStdString();
  return c;
}

std::string readFile(const std::filesystem::path & path)
{
  std::ifstream f(path);
  std::stringstream b;
  b << f.rdbuf();
  return b.str();
}

/// The names Window::localCommand answers, from its source.
/**
 * Every `command_name == QLatin1String("x")` and
 * `command_name.startsWith(QLatin1String("x"))` in its body; a trailing `_`
 * or space is the start of an argument (`clear_point_`, `pad `) and dropped.
 */
std::set<std::string> answered()
{
  const std::string text = readFile(std::filesystem::path(SOURCE_DIR) / "src" / "window_commands.cpp");
  const auto begin = text.find("bool Window::localCommand");
  const auto end = text.find("\n}\n", begin);
  EXPECT_NE(begin, std::string::npos);
  const std::string body = text.substr(begin, end - begin);
  static const std::regex call(
    R"(command_name(?:\s*==\s*|\.startsWith\()QLatin1String\(\"([a-z_ ]+)\"\))");
  std::set<std::string> out;
  for (auto it = std::sregex_iterator(body.begin(), body.end(), call);
    it != std::sregex_iterator(); ++it)
  {
    std::string name = (*it)[1].str();
    while (!name.empty() && (name.back() == '_' || name.back() == ' ')) {
      name.pop_back();
    }
    out.insert(name);
  }
  return out;
}

}  // namespace

TEST(Commands, the_catalogue_loads_and_is_complete)
{
  const auto c = loaded();
  std::set<QString> groups;
  for (const auto & g : c.groups()) {
    groups.insert(g.id);
    for (const auto & title : g.title) {
      EXPECT_FALSE(title.trimmed().isEmpty()) << "group " << g.id.toStdString();
    }
  }
  int seen = 0;
  for (const char * s : {"door", "gui"}) {
    for (const auto & e : c.section(QString::fromLatin1(s))) {
      ++seen;
      const std::string where = std::string(s) + "/" + e.name.toStdString();
      EXPECT_FALSE(e.usage.isEmpty()) << where;
      EXPECT_TRUE(groups.count(e.group)) << where << ": unknown group";
      for (const auto & line : e.summary) {
        EXPECT_FALSE(line.trimmed().isEmpty()) << where << ": a summary is missing";
      }
    }
  }
  // The door alone has some fifty actions: a sweep that finds few read nothing.
  EXPECT_GT(seen, 40);
}

TEST(Commands, the_gui_section_is_what_the_window_answers)
{
  const auto c = loaded();
  std::set<std::string> listed;
  for (const auto & e : c.section(QStringLiteral("gui"))) {
    listed.insert(e.name.toStdString());
  }
  const auto real = answered();
  EXPECT_GE(real.size(), 5u) << "the sweep of localCommand found too little";
  for (const auto & n : real) {
    EXPECT_TRUE(listed.count(n)) << "/" << n << " is answered but /help does not list it";
  }
  for (const auto & n : listed) {
    EXPECT_TRUE(real.count(n)) << "/help lists /" << n << " but the window does not answer it";
  }
}

TEST(Commands, one_command_is_found_with_or_without_its_slash)
{
  const auto c = loaded();
  const QStringList both = {QStringLiteral("gui"), QStringLiteral("door")};
  auto hits = c.find(both, QStringLiteral("/pad"));
  ASSERT_EQ(hits.size(), 1u);
  EXPECT_EQ(hits[0].first, QStringLiteral("gui"));
  EXPECT_EQ(c.find(both, QStringLiteral("tool")).size(), 1u);
  // The numbered form finds its entry; any other prefix does not.
  hits = c.find(both, QStringLiteral("clear_point_3"));
  ASSERT_EQ(hits.size(), 1u);
  EXPECT_EQ(hits[0].second->name, QStringLiteral("clear_point"));
  EXPECT_TRUE(c.find(both, QStringLiteral("tool_x")).empty());
  // The terminal's own are not this window's.
  EXPECT_TRUE(c.find(both, QStringLiteral("gui")).empty());
}

namespace
{
QStringList names(const std::vector<std::pair<QString, const barc_gui::CommandEntry *>> & hits)
{
  QStringList out;
  for (const auto & h : hits) {
    out << h.second->name;
  }
  return out;
}
}  // namespace

TEST(Commands, a_word_finds_by_name_keyword_and_summary_without_accents)
{
  const auto c = loaded();
  const QStringList both = {QStringLiteral("gui"), QStringLiteral("door")};
  // A keyword in Spanish finds the tool's commands.
  const QStringList pinza = names(c.search(both, QStringLiteral("pinza")));
  EXPECT_TRUE(pinza.contains(QStringLiteral("tool")));
  EXPECT_TRUE(pinza.contains(QStringLiteral("set_tool")));
  // Accents do not matter; every word must be found.
  const QStringList teach = names(c.search(both, QStringLiteral("ensenar punto")));
  EXPECT_TRUE(teach.contains(QStringLiteral("teach_save")));
  EXPECT_FALSE(teach.contains(QStringLiteral("tool")));
  // Names that start with the text come first, in the file's order.
  const QStringList cur = names(c.search(both, QStringLiteral("teach_cur")));
  ASSERT_GE(cur.size(), 3);
  EXPECT_EQ(cur.mid(0, 3), (QStringList{QStringLiteral("teach_cursor"),
    QStringLiteral("teach_cursor_next"), QStringLiteral("teach_cursor_prev")}));
  EXPECT_EQ(CommandCatalog::fold(QStringLiteral("Enseñar ÁNGULO")), QStringLiteral("ensenar angulo"));
}

TEST(Commands, every_command_is_under_one_topic_and_no_topic_is_a_command)
{
  const auto c = loaded();
  const QStringList both = {QStringLiteral("gui"), QStringLiteral("door")};
  std::size_t listed = 0;
  for (const auto & id : c.topics(both)) {
    listed += c.inTopic(both, id).size();
    EXPECT_TRUE(c.find(both, id).empty()) << id.toStdString() << " is a topic and a command";
  }
  EXPECT_EQ(listed, c.section(QStringLiteral("gui")).size() + c.section(QStringLiteral("door")).size());
  // The terminal's topic is not this window's.
  EXPECT_FALSE(c.topics(both).contains(QStringLiteral("terminal")));
}

TEST(Commands, the_box_offers_what_the_text_finds)
{
  const auto c = loaded();
  auto inserts = [&c](const QString & typed) {
      QStringList out;
      for (const auto & row : c.completions(typed)) {
        out << row.insert;
      }
      return out;
    };
  // The window's commands with their slash, the door's without.
  EXPECT_TRUE(inserts(QStringLiteral("pad")).contains(QStringLiteral("/pad")));
  EXPECT_TRUE(inserts(QStringLiteral("cero")).contains(QStringLiteral("set_zero")));
  // A command that takes an argument comes with a space after it.
  for (const auto & row : c.completions(QStringLiteral("jog"))) {
    if (row.insert == QLatin1String("jog")) {
      EXPECT_TRUE(row.takes_argument);
    }
    if (row.insert == QLatin1String("home")) {
      EXPECT_FALSE(row.takes_argument);
    }
  }
  // `/help ` offers the topics and the console.
  const QStringList help = inserts(QStringLiteral("/help "));
  EXPECT_TRUE(help.contains(QStringLiteral("/help motion")));
  EXPECT_TRUE(help.contains(QStringLiteral("/help console")));
  // Once the first word is a command, the rest is its argument: nothing.
  EXPECT_TRUE(inserts(QStringLiteral("jog +z")).isEmpty());
  EXPECT_TRUE(inserts(QStringLiteral("set_zero ")).isEmpty());
  EXPECT_TRUE(inserts(QString()).isEmpty());
}

TEST(Commands, a_help_line_follows_the_language)
{
  // The log stores "door:tool" and asks at paint time: the language of now.
  auto & c = barc_gui::commands();
  ASSERT_TRUE(c.load(CATALOGUE)) << c.error().toStdString();
  barc_gui::t().change(Language::ES);
  const QString es = c.summary(QStringLiteral("door:tool"));
  const QString group_es = c.groupTitle(QStringLiteral("tools"));
  barc_gui::t().change(Language::EN);
  const QString en = c.summary(QStringLiteral("door:tool"));
  EXPECT_NE(es, en);
  EXPECT_TRUE(es.contains(QStringLiteral("herramienta montada")));
  EXPECT_EQ(c.groupTitle(QStringLiteral("tools")), QStringLiteral("The tool"));
  EXPECT_EQ(group_es, QStringLiteral("La herramienta"));
  // An unknown id comes back as it is, visible rather than blank.
  EXPECT_EQ(c.summary(QStringLiteral("door:nothing")), QStringLiteral("door:nothing"));
  barc_gui::t().change(Language::ES);
}

TEST(Commands, an_unreadable_file_says_so)
{
  CommandCatalog c;
  EXPECT_FALSE(c.load("/nonexistent/commands.yaml"));
  EXPECT_FALSE(c.ok());
  EXPECT_FALSE(c.error().isEmpty());
  EXPECT_FALSE(c.load(std::string()));
}

int main(int argc, char ** argv)
{
  QCoreApplication app(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
