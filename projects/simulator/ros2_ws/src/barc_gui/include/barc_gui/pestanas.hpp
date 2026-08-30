// Las pestanas que no son Estado.
//
// La de movimiento sigue la distribucion del panel de control de bCNC, que es
// la interfaz en la que este proyecto piensa: ajustes arriba, la cruceta en el
// centro, y el paso a su derecha con los multiplicadores.
//
// LO QUE SE OFRECE ES LO QUE input_router SABE HACER, y ni una cosa mas. Su
// vocabulario es la especificacion de esta ventana: un boton para algo que no
// esta ahi tendria que saltarse el nodo, y entonces habria dos puertas por las
// que mandar al brazo. Por eso aqui no hay control de velocidad -- no existe
// `set_speed` -- y por eso el jog conoce x, y, z, rx, ry, rz y j1..j6.
//
// SOLO CARTESIANAS (2026-08-30). El selector de sistema de coordenadas estuvo
// aqui y se quito con el resto de lo curvilineo: se implemento antes de tiempo,
// cuando el sistema no tiene ni una beta, y sostener tres sistemas en cada capa
// multiplica el trabajo de cada cambio en la unica que se usa. El codigo no se
// borro -- esta comentado en motion_controller y en input_router, con la nota
// de para que era -- y `Sistema` sigue existiendo en paneles_estado.hpp porque
// el panel de posicion lo sabe leer. Lo que no hay es por donde elegirlo.

#ifndef BARC_GUI__PESTANAS_HPP_
#define BARC_GUI__PESTANAS_HPP_

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QWidget>

#include "barc_gui/paneles_estado.hpp"
#include "barc_gui/puente.hpp"

namespace barc_gui
{

class SinRueda;   // en ventana.hpp

/// Jog, paso, marco y metas. Todo lo que mueve el brazo a mano.
class PestanaMovimiento : public QWidget
{
  Q_OBJECT

public:
  explicit PestanaMovimiento(Puente * puente);

  /// El marco que el SISTEMA dice que esta activo, no el que se pidio.
  void actualizar(const sim_interfaces::msg::SystemState & estado);
  void ponerTcp(const LecturaTcp & tcp);
  void ponerOrigen(double x, double y, double z, bool puesto);
  void retraducir();

signals:
  /// Como se estan leyendo las coordenadas. AQUI se elige, porque es el menu
  /// que las va a usar para escribir una meta; la pestana de estado solo lo
  /// ensena, y se entera por esto.
  void modoCambio(bool relativo, barc_gui::Sistema sistema);

private:
  QWidget * construirCruceta();
  QWidget * construirRotaciones();
  QWidget * construirJuntas();
  /// Un boton de jog: pide `jog <signo><eje>` y ya esta.
  QPushButton * botonJog(const QString & etiqueta, const QString & eje);
  void mandarPaso();
  void anunciarModo();
  /// Pone los nombres y unidades de los ejes. Hoy siempre cartesianas; se
  /// queda como funcion porque es el sitio donde volvera a haber una eleccion.
  void aplicarSistema();
  void mandarMeta();
  Sistema sistemaElegido() const;
  void escalarPaso(double factor);

  Puente * puente_ {nullptr};

  QGroupBox * g_ajustes_ {nullptr};
  QGroupBox * g_cruceta_ {nullptr};
  QGroupBox * g_juntas_ {nullptr};
  QGroupBox * g_coords_ {nullptr};
  QGroupBox * g_metas_ {nullptr};

  PanelPosicion * posicion_ {nullptr};

  QLabel * e_marco_ {nullptr};
  SinRueda * marco_ {nullptr};
  QLabel * e_paso_ {nullptr};
  QDoubleSpinBox * paso_mm_ {nullptr};
  QDoubleSpinBox * paso_deg_ {nullptr};
  QPushButton * por10_ {nullptr};
  QPushButton * entre10_ {nullptr};

  // El jog y la meta se renombran juntos, porque son el mismo sistema de
  // coordenadas visto de dos maneras: uno lo recorre y la otra lo escribe.
  QPushButton * b_a_mas_ {nullptr};
  QPushButton * b_a_menos_ {nullptr};
  QPushButton * b_b_mas_ {nullptr};
  QPushButton * b_b_menos_ {nullptr};
  QPushButton * b_c_mas_ {nullptr};
  QPushButton * b_c_menos_ {nullptr};
  QLabel * e_eje_a_ {nullptr};
  QLabel * e_eje_b_ {nullptr};
  QLabel * e_eje_c_ {nullptr};

  QLabel * e_meta_[3] {nullptr, nullptr, nullptr};
  QDoubleSpinBox * meta_[3] {nullptr, nullptr, nullptr};
  QCheckBox * orientar_ {nullptr};
  QDoubleSpinBox * rpy_[3] {nullptr, nullptr, nullptr};
  QLabel * e_camino_ {nullptr};
  SinRueda * camino_ {nullptr};
  QPushButton * ir_meta_ {nullptr};

  QLabel * e_punto_ {nullptr};
  QLineEdit * punto_ {nullptr};
  QPushButton * ir_ {nullptr};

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
