// Los textos de la interfaz, en los dos idiomas.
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
//   `comprobar()`, que los tests llaman.
//
// LOS HUECOS VAN POR POSICION, NO POR NOMBRE
//   En la version de Python eran `{que}`; aqui son `%1`, `%2`, que es lo que
//   entiende `QString::arg()`. Es el mismo texto con otra sintaxis, y
//   `comprobar()` vigila que los dos idiomas tengan los mismos.
//
// LO QUE NO ESTA AQUI
//   Solo las palabras propias de este programa. Lo que dicen los OTROS nodos
//   -- `status_message`, el detalle y la accion de una alarma, cada linea de
//   `/ui/event_log` -- llega ya redactado y lo traduce `barc_translator`, al que
//   el puente pregunta. Ese reparto es el punto: este archivo cambia cuando
//   crece la interfaz, y el vocabulario del sistema cuando cambia el sistema,
//   y ninguno arrastra al otro.

#ifndef BARC_GUI__TEXTOS_HPP_
#define BARC_GUI__TEXTOS_HPP_

#include <array>
#include <map>
#include <string>
#include <vector>

#include <QString>

namespace barc_gui
{

/// Los idiomas, en el orden en que estan en cada entrada.
enum class Idioma : std::size_t {ES = 0, EN = 1};
constexpr std::size_t kNumIdiomas = 2;

using Entrada = std::array<QString, kNumIdiomas>;

/// La tabla entera. Generada desde la version de Python.
const std::map<std::string, Entrada> & tabla();

/// Guarda el idioma actual y reparte textos.
/**
 * Uno solo, alcanzable como `t(...)`, para que un widget metido en un panel de
 * la fase cinco no tenga que recibir un traductor por cuatro constructores.
 */
class Traductor
{
public:
  Idioma idioma() const {return idioma_;}

  /// Devuelve true si el idioma cambio de verdad.
  bool cambiar(const QString & codigo);
  bool cambiar(Idioma idioma);

  /// El texto de esa clave. Una clave que falta sale como `<clave?>`.
  /**
   * Visible a proposito: una clave que falta y se pinta vacia es una etiqueta
   * que nadie nota que falta hasta que alguien pregunta para que es ese hueco.
   */
  QString operator()(const std::string & clave) const;

private:
  Idioma idioma_ {Idioma::ES};
};

/// El traductor del programa.
Traductor & t();

/// Atajo: `T("clave")` en vez de `t()("clave")`.
inline QString T(const std::string & clave) {return t()(clave);}
/// La misma, para quien ya tiene la clave en QString: los sitios que la eligen
/// con un switch la tienen ya en QString y escribirian `.toStdString()` a mano.
inline QString T(const QString & clave) {return t()(clave.toStdString());}
/// Y la de los literales, que son casi todas las llamadas.
/**
 * Hace falta EXPLICITAMENTE. Sin ella, `T("modo_idle")` es ambigua: tanto
 * std::string como QString se construyen desde `const char *`, las dos
 * conversiones valen lo mismo y el compilador no elige. Esta es coincidencia
 * exacta, asi que gana sin empate.
 */
inline QString T(const char * clave) {return t()(std::string(clave));}

/// El codigo de un idioma ("es", "en") y su nombre para el menu.
QString codigo(Idioma idioma);
QString nombre(Idioma idioma);

/// Cada clave tiene los dos idiomas y los mismos huecos en cada uno.
/**
 * Un hueco que existe en un idioma y no en el otro no falla donde se escribe:
 * falla al sustituir, en ese idioma, delante de quien lo eligio.
 */
std::vector<std::string> comprobar();

}  // namespace barc_gui

#endif  // BARC_GUI__TEXTOS_HPP_
