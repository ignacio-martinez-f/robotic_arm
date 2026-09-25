// That the text table and the code say the same thing.
//
// WHY THIS TEST EXISTS
//   A key that the code asks for and the table lacks does not fail at compile
//   time -- a key is a string -- nor at run time, because the translator
//   returns `<key?>` on purpose so that a gap shows instead of staying blank.
//   It only shows by looking closely at the screen, in the right language.
//
//   The other tests check that the table is CONSISTENT with itself: both
//   languages present, placeholders matching. This one checks that what the
//   code ASKS FOR exists, which is a different thing.
//
// IT READS THE REAL SOURCES
//   Not a copy: CMake passes it the directory. A new file is picked up on its
//   own.

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "barc_gui/texts.hpp"

namespace
{

/// Keys that are in the table and that NOBODY cites, on purpose.
/**
 * This is not a list of exceptions to silence the test: it declares that they
 * are kept and why. If a key falls out of use and is not listed here, the test
 * fails and someone has to decide -- delete it or list it. That keeps the
 * table free of leftovers, which is how two keys for the same thing appear and
 * someone picks the one nobody reads.
 */
const std::set<std::string> & kept()
{
  static const std::set<std::string> kKept = {
    // The coordinate-system selector label, frozen with the curvilinear systems.
    "mov_system",
    // The taught point is not in Goals: a taught point is picked from a list,
    // which is the Routes tab, not typed as "route/point" by hand. Its texts
    // are kept for that tab.
    "mov_taught", "mov_point_hint",
    // The arc, frozen: from the rest posture the wrist is singular and no arc leaves it.
    "mov_circ_sweep_help", "mov_circ_alpha_help", "mov_circ_turn_help",
    // The short label of the port selector. The first row of the link panel
    // says "Connect via:" so as not to clash with the Mode box; "Port:" is
    // kept for a summary of the open port, which is not painted today.
    "port_label",
  };
  return kKept;
}

/// The file's text without comments.
/**
 * It is needed: texts.hpp documents its use with an example `T(key)`, and
 * without stripping comments the test would take it for a real key and fail
 * over something that does not exist.
 *
 * It knows nothing about strings: a `//` INSIDE a string would eat the rest of
 * the line. There is none today, and if there were, the symptom would be a key
 * the test stops seeing, not a false failure.
 */
std::string stripComments(std::string s)
{
  static const std::regex block(R"(/\*[\s\S]*?\*/)");
  s = std::regex_replace(s, block, "");
  std::string out;
  std::istringstream stream(s);
  std::string line;
  while (std::getline(stream, line)) {
    const auto p = line.find("//");
    out += (p == std::string::npos ? line : line.substr(0, p));
    out += '\n';
  }
  return out;
}

std::string readFile(const std::filesystem::path & path)
{
  std::ifstream f(path);
  std::stringstream b;
  b << f.rdbuf();
  return b.str();
}

/// The program: the sources minus the table, which is what they are compared
/// against.
/**
 * The TESTS do not count, and not by oversight. test_texts.cpp asks on purpose
 * for a key that does not exist -- it checks that it is painted as <key?>
 * instead of leaving a gap -- and counting it here would make this test fail
 * over what that one verifies. The other way round too: a key cited only by a
 * test is not in use either, so leaving tests out works in both directions.
 */
std::vector<std::filesystem::path> sources()
{
  std::vector<std::filesystem::path> out;
  const std::filesystem::path root(SOURCE_DIR);
  for (const char * sub : {"src", "include/barc_gui"}) {
    const auto dir = root / sub;
    if (!std::filesystem::exists(dir)) {
      continue;
    }
    for (const auto & e : std::filesystem::directory_iterator(dir)) {
      const auto n = e.path().filename().string();
      if (n == "texts.cpp") {
        continue;
      }
      const auto ext = e.path().extension().string();
      if (ext == ".cpp" || ext == ".hpp") {
        out.push_back(e.path());
      }
    }
  }
  std::sort(out.begin(), out.end());
  return out;
}

}  // namespace

TEST(Keys, no_requested_key_is_missing)
{
  // What `T("something")` asks for must exist. This is the case that slips
  // past the compiler.
  static const std::regex call(R"(\bT\(\"([a-z0-9_]+)\"\))");
  const auto & table = barc_gui::table();
  int looked = 0;

  for (const auto & path : sources()) {
    const std::string text = stripComments(readFile(path));
    for (auto it = std::sregex_iterator(text.begin(), text.end(), call);
      it != std::sregex_iterator(); ++it)
    {
      const std::string key = (*it)[1].str();
      ++looked;
      EXPECT_NE(table.find(key), table.end())
        << "the key \"" << key << "\", requested in "
        << path.filename().string()
        << ", is not in the table: it would show on screen as <" << key << "?>";
    }
  }
  // If the sweep stops finding calls, the test would pass without looking.
  EXPECT_GT(looked, 50) << "the sweep is not finding the calls to T()";
}

TEST(Keys, no_unused_key_left_undeclared)
{
  // The other way round: a key nobody uses is a leftover. Keeping it is
  // allowed, but it has to be SAID -- see kept() -- so that the table does not
  // fill up with texts nobody reads.
  //
  // Bare strings are searched, not only calls to `T()`: some keys are picked
  // in a switch and travel in a variable, like the alarm causes or the tab
  // names.
  static const std::regex literal(R"(\"([a-z0-9_]+)\")");
  std::set<std::string> cited;
  for (const auto & path : sources()) {
    const std::string text = stripComments(readFile(path));
    for (auto it = std::sregex_iterator(text.begin(), text.end(), literal);
      it != std::sregex_iterator(); ++it)
    {
      cited.insert((*it)[1].str());
    }
  }

  for (const auto & entry_pair : barc_gui::table()) {
    const std::string key(entry_pair.first);
    if (cited.count(key) || kept().count(key)) {
      continue;
    }
    ADD_FAILURE()
      << "nobody cites the key \"" << key << "\". If it is spare, remove it; "
      << "if it is kept on purpose, add it to kept() with the reason";
  }
}

TEST(Keys, kept_keys_still_exist)
{
  // A kept list that names keys that do not exist is a list nobody has
  // reread. This fails on its own when that happens.
  const auto & table = barc_gui::table();
  for (const auto & key : kept()) {
    EXPECT_NE(table.find(key), table.end())
      << "kept() names \"" << key << "\", which is not in the table";
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
