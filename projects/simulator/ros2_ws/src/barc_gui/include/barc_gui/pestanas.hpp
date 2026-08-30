// Las pestanas que no son Estado.
//
// La de movimiento sigue la distribucion del panel de control de bCNC, que es
// la interfaz en la que este proyecto piensa: ajustes arriba, la cruceta en el
// centro, y el paso a su derecha con los multiplicadores.
//
// LO QUE SE OFRECE ES LO QUE input_router SABE HACER, y ni una cosa mas. Su
// vocabulario es la especificacion de esta ventana: un boton para algo que no
// esta ahi tendria que saltarse el nodo, y entonces habria dos puertas por las
// que mandar al brazo. Por eso aqui no hay selector de espacio ni de velocidad
// -- no existen `set_space` ni `set_speed` -- y por eso el jog curvilineo no
// aparece: `_act_jog` conoce x, y, z, rx, ry, rz y j1..j6, y nada mas.

#ifndef BARC_GUI__PESTANAS_HPP_
#define BARC_GUI__PESTANAS_HPP_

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
  void ponerOrigen(double x, double y, double z);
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
  void escalarPaso(double factor);

  Puente * puente_ {nullptr};

  QGroupBox * g_ajustes_ {nullptr};
  QGroupBox * g_cruceta_ {nullptr};
  QGroupBox * g_juntas_ {nullptr};
  QGroupBox * g_coords_ {nullptr};
  QGroupBox * g_metas_ {nullptr};

  PanelPosicion * posicion_ {nullptr};
  QLabel * e_referencia_ {nullptr};
  SinRueda * referencia_ {nullptr};
  QLabel * e_sistema_ {nullptr};
  SinRueda * sistema_ {nullptr};

  QLabel * e_marco_ {nullptr};
  SinRueda * marco_ {nullptr};
  QLabel * e_paso_ {nullptr};
  QDoubleSpinBox * paso_mm_ {nullptr};
  QDoubleSpinBox * paso_deg_ {nullptr};
  QPushButton * por10_ {nullptr};
  QPushButton * entre10_ {nullptr};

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
