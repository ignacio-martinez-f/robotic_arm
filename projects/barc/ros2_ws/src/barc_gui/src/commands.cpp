// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Implements commands.hpp: loading commands.yaml and answering the lookups
// (find, search, topics, completions) the window's `/help` and the command box
// make.

#include "barc_gui/commands.hpp"

#include <exception>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

namespace barc_gui
{

namespace
{

/// A YAML scalar as a QString; empty if the node is missing.
QString str(const YAML::Node & node)
{
  return node ? QString::fromStdString(node.as<std::string>()) : QString();
}

/// {en: ..., es: ...} into an Entry, by each Language's code.
Entry entry(const YAML::Node & node)
{
  Entry out;
  for (std::size_t i = 0; i < kNumLanguages; ++i) {
    const std::string lang = code(static_cast<Language>(i)).toStdString();
    out[i] = node ? str(node[lang]) : QString();
  }
  return out;
}

/// Reads one section of the file (a list of commands) into entries, with the
/// `words` a search looks at already folded. An absent section gives none.
std::vector<CommandEntry> readSection(const YAML::Node & node)
{
  std::vector<CommandEntry> out;
  if (!node || !node.IsSequence()) {
    return out;
  }
  for (const auto & e : node) {
    CommandEntry c;
    c.name = str(e["name"]);
    c.group = str(e["group"]);
    c.usage = str(e["usage"]);
    c.example = str(e["example"]);
    c.summary = entry(e["summary"]);
    // What a search looks at, folded once here: the name, the keywords and
    // the summaries of every language.
    QStringList words = {c.name};
    for (const auto & s : c.summary) {
      words << s;
    }
    const YAML::Node keywords = e["keywords"];
    if (keywords && keywords.IsMap()) {
      for (const auto & lang : keywords) {
        for (const auto & word : lang.second) {
          words << str(word);
        }
      }
    }
    c.words = CommandCatalog::fold(words.join(QLatin1Char(' ')));
    out.push_back(c);
  }
  return out;
}

/// The text of `e` in the current language.
QString inLanguage(const Entry & e)
{
  return e[static_cast<std::size_t>(t().language())];
}

}  // namespace

bool CommandCatalog::load(const std::string & path)
{
  groups_.clear();
  door_.clear();
  gui_.clear();
  terminal_.clear();
  if (path.empty()) {
    error_ = QStringLiteral("barc_input_router is not installed");
    return false;
  }
  try {
    const YAML::Node root = YAML::LoadFile(path);
    for (const auto & g : root["groups"]) {
      groups_.push_back({str(g["id"]), entry(g["title"])});
    }
    door_ = readSection(root["door"]);
    gui_ = readSection(root["gui"]);
    terminal_ = readSection(root["terminal"]);
  } catch (const std::exception & e) {
    error_ = QString::fromStdString(path + ": " + e.what());
    return false;
  }
  error_.clear();
  return true;
}

const std::vector<CommandEntry> & CommandCatalog::section(const QString & name) const
{
  static const std::vector<CommandEntry> kNone;
  if (name == QLatin1String("door")) {return door_;}
  if (name == QLatin1String("gui")) {return gui_;}
  if (name == QLatin1String("terminal")) {return terminal_;}
  return kNone;
}

QString CommandCatalog::groupTitle(const QString & id) const
{
  for (const auto & g : groups_) {
    if (g.id == id) {
      return inLanguage(g.title);
    }
  }
  return id;
}

QString CommandCatalog::summary(const QString & id) const
{
  const int cut = id.indexOf(QLatin1Char(':'));
  if (cut > 0) {
    const QString name = id.mid(cut + 1);
    for (const auto & e : section(id.left(cut))) {
      if (e.name == name) {
        return inLanguage(e.summary);
      }
    }
  }
  return id;
}

std::vector<std::pair<QString, const CommandEntry *>> CommandCatalog::find(
  const QStringList & sections, const QString & name) const
{
  QString n = name.trimmed().toLower();
  while (n.startsWith(QLatin1Char('/'))) {
    n.remove(0, 1);
  }
  std::vector<std::pair<QString, const CommandEntry *>> exact, numbered;
  for (const auto & s : sections) {
    for (const auto & e : section(s)) {
      if (e.name == n) {
        exact.emplace_back(s, &e);
      } else if (n.startsWith(e.name + QLatin1Char('_'))) {
        const QString rest = n.mid(e.name.size() + 1);
        bool digits = false;
        rest.toUInt(&digits);
        if (digits || rest == QLatin1String("all")) {
          numbered.emplace_back(s, &e);
        }
      }
    }
  }
  return exact.empty() ? numbered : exact;
}

QStringList CommandCatalog::topics(const QStringList & sections) const
{
  QStringList out;
  for (const auto & g : groups_) {
    if (!inTopic(sections, g.id).empty()) {
      out << g.id;
    }
  }
  return out;
}

std::vector<std::pair<QString, const CommandEntry *>> CommandCatalog::inTopic(
  const QStringList & sections, const QString & id) const
{
  std::vector<std::pair<QString, const CommandEntry *>> out;
  for (const auto & s : sections) {
    for (const auto & e : section(s)) {
      if (e.group == id) {
        out.emplace_back(s, &e);
      }
    }
  }
  return out;
}

QString CommandCatalog::fold(const QString & text)
{
  // NFD splits a letter from its accent; the accents are then dropped.
  const QString decomposed = text.toLower().normalized(QString::NormalizationForm_D);
  QString out;
  out.reserve(decomposed.size());
  for (const QChar c : decomposed) {
    if (c.category() != QChar::Mark_NonSpacing) {
      out.append(c);
    }
  }
  return out;
}

std::vector<std::pair<QString, const CommandEntry *>> CommandCatalog::search(
  const QStringList & sections, const QString & text) const
{
  QString query = fold(text).trimmed();
  while (query.startsWith(QLatin1Char('/'))) {
    query.remove(0, 1);
  }
  const QStringList terms = query.split(QLatin1Char(' '), Qt::SkipEmptyParts);
  std::vector<std::pair<QString, const CommandEntry *>> ranked[3];
  if (terms.isEmpty()) {
    return {};
  }
  for (const auto & s : sections) {
    for (const auto & e : section(s)) {
      bool all = true;
      for (const auto & term : terms) {
        all = all && e.words.contains(term);
      }
      if (!all) {
        continue;
      }
      const QString name = fold(e.name);
      const int rank = name.startsWith(query) ? 0 : (name.contains(query) ? 1 : 2);
      ranked[rank].emplace_back(s, &e);
    }
  }
  std::vector<std::pair<QString, const CommandEntry *>> out;
  for (auto & r : ranked) {
    out.insert(out.end(), r.begin(), r.end());
  }
  return out;
}

std::vector<CommandCatalog::Completion> CommandCatalog::completions(const QString & typed) const
{
  std::vector<Completion> out;
  const QString text = typed.trimmed();
  if (text.isEmpty()) {
    return out;
  }
  const QStringList both = {QStringLiteral("gui"), QStringLiteral("door")};
  // `/help ` and what follows: the topics that start like it, then the
  // commands the rest finds, offered as `/help <name>`.
  const QString help = QStringLiteral("/help");
  if (text.startsWith(help + QLatin1Char(' ')) || text == help) {
    const QString rest = fold(text.mid(help.size()).trimmed());
    for (const auto & id : topics(both)) {
      if (id.startsWith(rest)) {
        const QString row = help + QLatin1Char(' ') + id;
        out.push_back({row, row + QStringLiteral("   ") + groupTitle(id), false});
      }
    }
    if (QStringLiteral("console").startsWith(rest)) {
      const QString row = help + QStringLiteral(" console");
      out.push_back({row, row, false});
    }
    if (!rest.isEmpty()) {
      for (const auto & hit : search(both, rest)) {
        const QString row = help + QLatin1Char(' ') + hit.second->name;
        out.push_back({row, row + QStringLiteral("   ") + inLanguage(hit.second->summary), false});
      }
    }
    return out;
  }
  // Once the first word is a command, what follows is its argument: nothing
  // to offer, or taking a row would wipe the argument. Several words that do
  // not start with a command are a search (`ensenar punto`).
  if (text.contains(QLatin1Char(' ')) || typed.endsWith(QLatin1Char(' '))) {
    if (!find(both, text.section(QLatin1Char(' '), 0, 0)).empty()) {
      return out;
    }
  }
  for (const auto & hit : search(both, text)) {
    const CommandEntry & e = *hit.second;
    const QString row = (hit.first == QLatin1String("gui") ? QStringLiteral("/") : QString()) + e.name;
    out.push_back({row, row + QStringLiteral("   ") + inLanguage(e.summary), e.usage != row});
  }
  return out;
}

std::string CommandCatalog::defaultPath()
{
  try {
    return ament_index_cpp::get_package_share_directory("barc_input_router") +
           "/config/commands.yaml";
  } catch (const std::exception &) {
    return std::string();
  }
}

CommandCatalog & commands()
{
  static CommandCatalog catalog = [] {
      CommandCatalog c;
      c.load(CommandCatalog::defaultPath());
      return c;
    }();
  return catalog;
}

}  // namespace barc_gui
