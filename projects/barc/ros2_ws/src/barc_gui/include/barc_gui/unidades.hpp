// En que unidad se leen y se escriben los angulos.
//
// UNA SOLA para toda la ventana, y por eso vive aqui y no en el panel que la
// enciende. Un panel que mostrase grados junto a otro en radianes seria la
// clase de pantalla en la que un numero copiado de arriba abajo mueve el brazo
// a otro sitio.
//
// POR DEBAJO SIEMPRE HAY GRADOS. input_router habla en grados -- `jog +rx:5`,
// `set_jog_step deg:5`, `joint j3:45` -- y esto solo cambia como se ensena y
// como se lee lo que teclea el operador. Convertir en la frontera y no antes
// significa que el registro, los mensajes de rechazo y lo que se escribiria a
// mano en la linea de comando siguen diciendo lo mismo pase lo que pase.
//
// Cambiarla es como cambiar de idioma: se repinta la ventana entera. Por eso
// el interruptor no repinta nada por su cuenta -- avisa, y quien manda en la
// ventana vuelve a pedir el texto a todo el mundo.

#ifndef BARC_GUI__UNIDADES_HPP_
#define BARC_GUI__UNIDADES_HPP_

#include <QString>

namespace barc_gui
{

enum class Angulo
{
  Grados,
  Radianes,
};

/// La unidad de angulo de toda la ventana.
class Unidades
{
public:
  static Unidades & yo();

  Angulo angulo() const {return angulo_;}
  /// Devuelve true si de verdad cambio, para no repintar de balde.
  bool cambiar(Angulo a);
  void alternar() {cambiar(angulo_ == Angulo::Grados ? Angulo::Radianes : Angulo::Grados);}

  /// De grados -- lo que se guarda y lo que viaja -- a lo que se ensena.
  double mostrar(double grados) const;
  /// Y al reves: de lo que el operador teclea a grados.
  double aGrados(double valor) const;

  /// El sufijo que acompana a un numero, con su espacio delante.
  QString sufijo() const;
  /// Como se llama la unidad, para el boton que la cambia.
  QString nombre() const;
  /// Cuantos decimales se ENSENAN. No recorta el numero: solo el display.
  int decimales() const;
  /// Un valor en grados, escrito ya en la unidad de ahora y sin sufijo.
  /**
   * Existe para que la lista de pasos, la linea de juntas y las coordenadas no
   * elijan cada una su formato: en radianes se veian a la vez 0.004363 y
   * 0.0044 para el mismo paso. Decimales fijos, dos en grados y tres en
   * radianes, para que el punto decimal caiga en el mismo sitio en toda una
   * columna.
   */
  QString formatear(double grados) const;

private:
  Unidades() = default;
  Angulo angulo_ {Angulo::Grados};
};

inline Unidades & unidades() {return Unidades::yo();}

}  // namespace barc_gui

#endif  // BARC_GUI__UNIDADES_HPP_
