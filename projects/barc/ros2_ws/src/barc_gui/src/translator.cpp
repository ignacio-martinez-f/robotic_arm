// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include "barc_gui/texts.hpp"

#include <QRegularExpression>
#include <QSet>

namespace barc_gui
{

namespace
{
const QString kCodes[kNumLanguages] = {QStringLiteral("es"), QStringLiteral("en")};
const QString kNames[kNumLanguages] = {QStringLiteral("Espanol"), QStringLiteral("English")};
}  // namespace

QString code(Language language) {return kCodes[static_cast<std::size_t>(language)];}
QString name(Language language) {return kNames[static_cast<std::size_t>(language)];}

bool Translator::change(Language language)
{
  if (language == language_) {
    return false;
  }
  language_ = language;
  return true;
}

bool Translator::change(const QString & c)
{
  for (std::size_t i = 0; i < kNumLanguages; ++i) {
    if (kCodes[i] == c) {
      return change(static_cast<Language>(i));
    }
  }
  // A language that does not exist is ignored and the current one stays: that
  // beats leaving the window in a state nobody chose.
  //
  // Un idioma que no existe se ignora y se queda el que hay: es preferible a
  // dejar la ventana en un estado que nadie eligio.
  return false;
}

QString Translator::operator()(const std::string & key) const
{
  const auto & entries = table();
  auto it = entries.find(key);
  if (it == entries.end()) {
    return QStringLiteral("<%1?>").arg(QString::fromStdString(key));
  }
  return it->second[static_cast<std::size_t>(language_)];
}

Translator & t()
{
  static Translator single;
  return single;
}

std::vector<std::string> check()
{
  std::vector<std::string> problems;
  // Qt placeholders are %1..%9. They are compared by NUMBER, not by count: two
  // texts can have two placeholders each and be %1 %2 in one and %1 %3 in the
  // other, and then `arg()` leaves one unfilled in front of whoever reads it.
  //
  // Los huecos de Qt son %1..%9. Se comparan por NUMERO y no por cantidad: dos
  // textos pueden tener dos huecos cada uno y ser %1 %2 en uno y %1 %3 en otro,
  // y entonces `arg()` deja uno sin rellenar a la vista de quien lo lea.
  static const QRegularExpression slot_idx(QStringLiteral("%(\\d)"));

  for (const auto & [key, entry] : table()) {
    QSet<QString> reference;
    for (std::size_t i = 0; i < kNumLanguages; ++i) {
      const QString & text = entry[i];
      if (text.isEmpty()) {
        problems.push_back(key + ": " + kCodes[i].toStdString() + " empty");
      }
      QSet<QString> found;
      auto it = slot_idx.globalMatch(text);
      while (it.hasNext()) {
        found.insert(it.next().captured(1));
      }
      if (i == 0) {
        reference = found;
      } else if (found != reference) {
        problems.push_back(key + ": placeholders differ between languages");
      }
    }
  }
  return problems;
}

}  // namespace barc_gui
