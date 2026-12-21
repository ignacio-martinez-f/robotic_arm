// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The command catalogue, for the window's `/help` and the list that pops up
// under the command box as one types.
//
// WHERE IT COMES FROM
//   barc_input_router's config/commands.yaml, the one source of every
//   console's help: the door's actions, this window's own `/` commands and
//   barc_cmd.sh's. Its header says what an entry holds. This window shows the
//   `door` and `gui` sections and nothing of the `terminal` one: each console
//   answers its own commands.
//
//   Read from the installed share/ of barc_input_router (ament_index), once,
//   on first use. It is a file and not a question to input_router, so `/help`
//   answers with the system down too.
//
// HELP BY TOPIC, NOT ALL AT ONCE
//   Everything is a list read downwards, one item per line, and split so
//   that what is asked for comes alone instead of the whole catalogue at once
//   (the log shows eight lines; a list a little longer is fine, a wall of
//   fifty is not):
//     /help            the topics (the catalogue's groups)
//     /help <topic>    one topic's commands
//     /help <command>  one command: usage, summary, example
//     /help <word>     the commands that word finds (search())
//     /help console    how the command box works
//   And as one types, the command box pops up the commands the text finds,
//   the same search(): a name half remembered, or a word for what it does.
//
// SEARCHING BY WORDS
//   A word finds a command by its name, its `keywords` and its summary, in
//   every language and without accents (`ensenar` finds `enseñar`): the
//   operator types `pinza` and is offered the tool's commands. Names first,
//   then keywords, then summaries.
//
// WHY ITS TEXTS ARE NOT IN texts.cpp
//   The summaries are written once, for every console, in the catalogue, in
//   both languages. texts.cpp keeps only the window's own frame around them
//   (the header, the lines' shape, "no such command"). A help line in the log
//   stores the command's id, not its text, and is resolved when painted, so a
//   language switch repaints it in the new language like any own line.

#ifndef BARC_GUI__COMMANDS_HPP_
#define BARC_GUI__COMMANDS_HPP_

#include <string>
#include <utility>
#include <vector>

#include <QString>
#include <QStringList>

#include "barc_gui/texts.hpp"

namespace barc_gui
{

/// One command of the catalogue.
struct CommandEntry
{
  QString name;      // as typed, without the slash
  QString group;     // a CommandGroup id
  QString usage;     // how it is written, with its arguments
  QString example;   // empty if the catalogue gives none
  Entry summary;     // one line, per Language
  QString words;     // name, keywords and summaries of every language, folded
};

/// A heading of the list.
struct CommandGroup
{
  QString id;     // the key entries use in `group`
  Entry title;    // per Language
};

/// The catalogue read from commands.yaml: groups, and the commands of each
/// section (door, gui, terminal). Read-only after load().
class CommandCatalog
{
public:
  /// Reads the file; false, with error(), if it cannot be read or parsed.
  /// Called once, by commands().
  bool load(const std::string & path);
  /// True if the last load() succeeded.
  bool ok() const {return error_.isEmpty();}
  /// Why the last load() failed; empty if it did not.
  const QString & error() const {return error_;}

  /// The headings of the list, in the file's order.
  const std::vector<CommandGroup> & groups() const {return groups_;}
  /// "door", "gui" or "terminal"; empty for any other name.
  const std::vector<CommandEntry> & section(const QString & name) const;

  /// The group's title in the current language; the id if it is unknown.
  QString groupTitle(const QString & id) const;
  /// The summary of "section:name" in the current language; the id if unknown.
  QString summary(const QString & id) const;

  /// The entries of `sections` called `name`, as (section, entry).
  /**
   * A leading `/` is ignored, and an entry also answers its numbered form,
   * `<name>_<number>` or `<name>_all` (`clear_point_3` is `clear_point`).
   * The same rule as barc_input_router/commands.py's find().
   */
  std::vector<std::pair<QString, const CommandEntry *>> find(
    const QStringList & sections, const QString & name) const;
  /// The entries of `sections` a word finds, best first, as (section, entry).
  /**
   * Every word of `text` must be found (all of them, in any order) in the
   * entry's name, keywords or summaries, in any language and without
   * accents. Ranked: the name starting with the text, the name containing
   * it, then the rest; within a rank, the file's order.
   */
  std::vector<std::pair<QString, const CommandEntry *>> search(
    const QStringList & sections, const QString & text) const;
  /// Lower case without accents: what search() compares.
  static QString fold(const QString & text);

  /// The group ids with an entry in `sections`: the help topics, in order.
  QStringList topics(const QStringList & sections) const;
  /// The entries of topic `id` in `sections`, as (section, entry).
  std::vector<std::pair<QString, const CommandEntry *>> inTopic(
    const QStringList & sections, const QString & id) const;

  /// One row of the command box's pop-up list.
  struct Completion
  {
    QString insert;        // what goes into the box: `jog`, `/pad`, `/help motion`
    QString display;       // what the list shows: that, and its summary or title
    bool takes_argument;   // a space is added after it, ready for the argument
  };
  /// The rows the command box offers for what is typed, best first, in the
  /// current language: the door's actions and the window's `/` commands that
  /// search() finds, and `/help <topic>` while `/help ` is being typed.
  std::vector<Completion> completions(const QString & typed) const;

  /// commands.yaml in barc_input_router's share/; empty if not installed.
  static std::string defaultPath();

private:
  /// Why load() failed; "not loaded" until it succeeds.
  QString error_ {QStringLiteral("not loaded")};
  std::vector<CommandGroup> groups_;
  /// The commands of each section of the file.
  std::vector<CommandEntry> door_, gui_, terminal_;
};

/// The program's catalogue, loaded from defaultPath() on first use.
CommandCatalog & commands();

}  // namespace barc_gui

#endif  // BARC_GUI__COMMANDS_HPP_
