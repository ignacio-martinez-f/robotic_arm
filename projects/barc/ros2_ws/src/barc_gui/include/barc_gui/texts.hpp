// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The GUI's texts, in both languages.
//
// Los textos de la interfaz, en los dos idiomas.
//
// WHY A TABLE AND NOT THE Qt MECHANISM
//   `QTranslator` with .ts/.qm is the standard answer and brings a tool chain:
//   `lupdate` to extract, `lrelease` to compile, and one BINARY .qm per
//   language in the repository. This project keeps only what another machine
//   needs to clone and run, and a binary regenerated from a source nobody
//   reads is the opposite. A table is text, diffs, needs no build step, and
//   adding a language is one column.
//
//   The price is that nothing extracts strings by itself, so an untranslated
//   key survives until someone opens the GUI in the other language. Hence
//   `check()`, which the tests call.
//
// POR QUE UNA TABLA Y NO EL MECANISMO DE Qt
//   `QTranslator` con .ts/.qm es la respuesta estandar y trae cadena de
//   herramientas: `lupdate` para extraer, `lrelease` para compilar, y un .qm
//   BINARIO por idioma en el repositorio. Este proyecto guarda solo lo que otra
//   maquina necesita para clonar y correr, y un binario que hay que regenerar
//   de una fuente que nadie mira es lo contrario. Una tabla es texto, se
//   difunde, no necesita paso de compilacion, y anadir un idioma es una columna.
//
//   El precio es que nada extrae cadenas solo, asi que una clave sin traducir
//   sobrevive hasta que alguien abra la interfaz en el otro idioma. De ahi
//   `check()`, que los tests llaman.
//
// PLACEHOLDERS GO BY POSITION, NOT BY NAME
//   They are `%1`, `%2` because that is what `QString::arg()` understands, and
//   `check()` makes sure both languages carry the same ones.
//
// LOS HUECOS VAN POR POSICION, NO POR NOMBRE
//   Son `%1`, `%2` porque es lo que entiende `QString::arg()`, y `check()`
//   vigila que los dos idiomas tengan los mismos.
//
// WHAT IS NOT HERE
//   Only this program's own words. What the OTHER nodes say --
//   `status_message`, an alarm's detail and action, each `/ui/event_log` line --
//   arrives already written and is translated by `barc_translator`, which the
//   bridge asks. That split is the point: this file changes when the GUI
//   grows, the system vocabulary when the system changes, and neither drags
//   the other along.
//
// LO QUE NO ESTA AQUI
//   Solo las palabras propias de este programa. Lo que dicen los OTROS nodos
//   -- `status_message`, el detalle y la accion de una alarma, cada linea de
//   `/ui/event_log` -- llega ya redactado y lo traduce `barc_translator`, al que
//   el puente pregunta. Ese reparto es el punto: este archivo cambia cuando
//   crece la interfaz, y el vocabulario del sistema cuando cambia el sistema,
//   y ninguno arrastra al otro.

#ifndef BARC_GUI__TEXTS_HPP_
#define BARC_GUI__TEXTS_HPP_

#include <array>
#include <map>
#include <string>
#include <vector>

#include <QString>

namespace barc_gui
{

/// The languages, in the order they have in each entry.
/// Los idiomas, en el orden en que estan en cada entrada.
enum class Language : std::size_t {ES = 0, EN = 1};
constexpr std::size_t kNumLanguages = 2;

using Entry = std::array<QString, kNumLanguages>;

/// The whole table, defined in texts.cpp.
/// La tabla entera, definida en texts.cpp.
const std::map<std::string, Entry> & table();

/// Holds the current language and hands out texts.
/// Guarda el idioma actual y reparte textos.
/**
 * A single one, reachable as `t(...)`, so that a widget deep inside a panel
 * does not have to receive a translator through four constructors.
 *
 * Uno solo, alcanzable como `t(...)`, para que un widget metido en lo hondo de
 * un panel no tenga que recibir un traductor por cuatro constructores.
 */
class Translator
{
public:
  /// The language in use now.
  Language language() const {return language_;}

  /// Returns true if the language really changed.
  /// Devuelve true si el idioma cambio de verdad.
  bool change(const QString & code);
  /// The same, by Language.
  bool change(Language language);

  /// The text for that key. A missing key comes out as `<key?>`.
  /// El texto de esa clave. Una clave que falta sale como `<key?>`.
  /**
   * Visible on purpose: a missing key painted empty is a label nobody notices
   * is missing until someone asks what that gap is for.
   *
   * Visible a proposito: una clave que falta y se pinta vacia es una etiqueta
   * que nadie nota que falta hasta que alguien pregunta para que es ese hueco.
   */
  QString operator()(const std::string & key) const;

private:
  Language language_ {Language::ES};
};

/// The program's translator.
/// El traductor del programa.
Translator & t();

/// Shortcut: `T("key")` instead of `t()("key")`.
/// Atajo: `T("key")` en vez de `t()("key")`.
inline QString T(const std::string & key) {return t()(key);}
/// The same, for callers that already hold the key as a QString: the places
/// that pick it in a switch have it as a QString and would write
/// `.toStdString()` by hand.
/// La misma, para quien ya tiene la clave en QString: los sitios que la eligen
/// con un switch la tienen ya en QString y escribirian `.toStdString()` a mano.
inline QString T(const QString & key) {return t()(key.toStdString());}
/// And the one for literals, which are almost every call.
/// Y la de los literales, que son casi todas las llamadas.
/**
 * It is needed EXPLICITLY. Without it, `T("mode_idle")` is ambiguous: both
 * std::string and QString are built from `const char *`, the two conversions
 * rank the same and the compiler does not choose. This one is an exact match,
 * so it wins with no tie.
 *
 * Hace falta EXPLICITAMENTE. Sin ella, `T("mode_idle")` es ambigua: tanto
 * std::string como QString se construyen desde `const char *`, las dos
 * conversiones valen lo mismo y el compilador no elige. Esta es coincidencia
 * exacta, asi que gana sin empate.
 */
inline QString T(const char * key) {return t()(std::string(key));}

/// A language's code ("es", "en") and its name for the menu.
/// El codigo de un idioma ("es", "en") y su nombre para el menu.
QString code(Language language);
QString name(Language language);

/// Every key has both languages and the same placeholders in each.
/// Cada clave tiene los dos idiomas y los mismos huecos en cada uno.
/**
 * A placeholder that exists in one language and not in the other does not fail
 * where it is written: it fails when substituted, in that language, in front
 * of whoever chose it.
 *
 * Un hueco que existe en un idioma y no en el otro no falla donde se escribe:
 * falla al sustituir, en ese idioma, delante de quien lo eligio.
 */
std::vector<std::string> check();

}  // namespace barc_gui

#endif  // BARC_GUI__TEXTS_HPP_
