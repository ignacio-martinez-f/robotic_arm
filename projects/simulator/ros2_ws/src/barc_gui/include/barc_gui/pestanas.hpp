// Las pestanas que no son Estado.
//
// La de movimiento, de arriba abajo: el modo, donde esta la punta, y con que
// se mueve. Ese orden contesta las tres preguntas en el orden en que se hacen
// -- puedo mover, donde estoy, muevo -- y la primera va ANCLADA, fuera del
// area que se desplaza: saber si el brazo acepta ordenes no puede depender de
// haber subido el scroll.
//
// LO QUE SE OFRECE ES LO QUE input_router SABE HACER, y ni una cosa mas. Su
// vocabulario es la especificacion de esta ventana: un boton para algo que no
// esta ahi tendria que saltarse el nodo, y entonces habria dos puertas por las
// que mandar al brazo. Por eso no hay control de velocidad -- no existe
// `set_speed` -- y el jog conoce x, y, z, rx, ry, rz y j1..j6.
//
// SOLO CARTESIANAS (2026-08-30). Cilindricas y esfericas se congelaron: se
// implementaron antes de tiempo, cuando el sistema no tiene ni una beta, y
// sostener tres sistemas en cada capa multiplica el trabajo de cada cambio en
// la unica que se usa. El codigo esta comentado en motion_controller y en
// input_router con la nota de para que era.

#ifndef BARC_GUI__PESTANAS_HPP_
#define BARC_GUI__PESTANAS_HPP_

#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QWidget>

#include "barc_gui/paneles_estado.hpp"
#include "barc_gui/puente.hpp"

namespace barc_gui
{

class SinRueda;   // en ventana.hpp
class PanelModo;  // en ventana.hpp

/// Donde esta la punta, dibujado en vez de escrito.
/**
 * Seis numeros con su eje delante, en dos bloques -- posicion y orientacion --
 * y cada letra del color con el que sale ese eje en la vista 3D. Una linea de
 * texto corrido cabe en menos sitio y se lee peor: hay que contar comas para
 * saber cual es la Y, y a la orientacion no le queda hueco.
 *
 * Y AQUI se elige el espacio de trabajo, porque es donde se ven sus numeros.
 * Elegirlo en otro sitio obligaria a ir y volver para comprobar que el cambio
 * hizo lo que se esperaba.
 */
class PanelCoordenadas : public QGroupBox
{
  Q_OBJECT

public:
  explicit PanelCoordenadas(Puente * puente);

  void ponerTcp(const LecturaTcp & tcp);
  /// El espacio activo y su origen, tal como los dice el sistema.
  void actualizar(const sim_interfaces::msg::SystemState & estado);
  void retraducir();

private:
  void pintar();

  Puente * puente_ {nullptr};
  QLabel * e_posicion_ {nullptr};
  QLabel * e_orientacion_ {nullptr};
  QLabel * valor_[6] {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  QLabel * e_espacio_ {nullptr};
  SinRueda * espacio_ {nullptr};
  QLabel * aviso_ {nullptr};

  LecturaTcp tcp_;
  double origen_[3] {0.0, 0.0, 0.0};
  bool origen_puesto_ {false};
  int espacio_activo_ {0};
  /// Para no reenviar `set_work_space` cuando el desplegable cambia porque lo
  /// movio el sistema: seria pedirle que haga lo que ya hizo.
  bool poniendo_espacio_ {false};
};

/// Jog, paso y marco. Todo lo que mueve el brazo a mano.
class PestanaMovimiento : public QWidget
{
  Q_OBJECT

public:
  explicit PestanaMovimiento(Puente * puente);

  void actualizar(const sim_interfaces::msg::SystemState & estado);
  void ponerTcp(const LecturaTcp & tcp);
  void retraducir();

private:
  QWidget * construirCruceta();
  QWidget * construirRotaciones();
  QWidget * construirJuntas();
  /// Un boton de jog: pide `jog <signo><eje>` y ya esta.
  QPushButton * botonJog(const QString & etiqueta, const QString & eje);
  void mandarPaso();
  void escalarPaso(double factor);

  Puente * puente_ {nullptr};

  /// Anclado arriba, fuera del scroll. Ver la cabecera del fichero.
  PanelModo * modo_ {nullptr};
  PanelCoordenadas * coords_ {nullptr};
  QGroupBox * g_jog_ {nullptr};
  QGroupBox * g_metas_ {nullptr};

  QLabel * e_marco_ {nullptr};
  SinRueda * marco_ {nullptr};
  QLabel * e_paso_ {nullptr};
  QDoubleSpinBox * paso_mm_ {nullptr};
  QDoubleSpinBox * paso_deg_ {nullptr};
  QPushButton * por10_ {nullptr};
  QPushButton * entre10_ {nullptr};

  // El grupo de metas se retiro para rehacerlo; hoy solo dice que ira ahi. El
  // vocabulario que va a usar (`move` y `goto`) esta hecho y probado en
  // input_router, asi que lo que se rehace es la forma de pedirlo, no lo que
  // se pide.
  QLabel * metas_pendiente_ {nullptr};

  /// Para no reenviar `set_frame` cuando el desplegable cambia porque el
  /// sistema lo movio: eso seria pedirle que haga lo que ya hizo.
  bool poniendo_marco_ {false};
};

/// Una pestana que todavia no existe.
/**
 * Esta puesta a proposito y no escondida: el sitio de cada cosa se decide una
 * vez, y una pestana que aparece a mitad de camino mueve todas las demas
 * cuando el operador ya se habia aprendido donde estaban.
 */
class PestanaVacia : public QWidget
{
  Q_OBJECT

public:
  explicit PestanaVacia(const char * clave_titulo);
  void retraducir();

private:
  QLabel * texto_ {nullptr};
  const char * clave_titulo_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__PESTANAS_HPP_
