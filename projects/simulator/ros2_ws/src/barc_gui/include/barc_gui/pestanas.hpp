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

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QRadioButton>
#include <QLineEdit>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QWidget>

#include "barc_gui/paneles_estado.hpp"
#include "barc_gui/puente.hpp"
#include "barc_gui/unidades.hpp"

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
  /// Los angulos de las juntas, en una linea. No sustituye al panel de la
  /// pestana de estado: alli va cada una con su encoder y su holgura, aqui
  /// solo el numero, porque al mover interesa saber donde estan sin cambiar
  /// de pestana.
  void ponerJuntas(const LecturaJuntas & juntas);
  /// El espacio activo y su origen, tal como los dice el sistema.
  void actualizar(const barc_interfaces::msg::SystemState & estado);
  void retraducir();

private:
  void pintar();

  Puente * puente_ {nullptr};
  QLabel * e_posicion_ {nullptr};
  QLabel * e_orientacion_ {nullptr};
  QLabel * valor_[6] {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  /// Las tres de los angulos cambian con la unidad; las de mm, nunca.
  QLabel * unidad_[6] {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  QLabel * e_espacio_ {nullptr};
  SinRueda * espacio_ {nullptr};
  QLabel * aviso_ {nullptr};
  QLabel * juntas_ {nullptr};
  LecturaJuntas ultimas_juntas_;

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

  void actualizar(const barc_interfaces::msg::SystemState & estado);
  void ponerTcp(const LecturaTcp & tcp);
  void ponerJuntas(const LecturaJuntas & juntas);
  void retraducir();
  /// Borra un punto guardado. 0 los borra todos. Lo llama la barra de ordenes.
  void borrarPunto(int hueco);

signals:
  /// La unidad de angulo cambio. No se repinta desde aqui: manda la ventana,
  /// que es la unica que puede llegar a todos los paneles.
  void unidadCambio();
  /// Una linea para el registro de la ventana. Este panel no lo alcanza por su
  /// cuenta -- el registro es de la ventana -- y hacerle un hueco propio seria
  /// un segundo sitio donde salen mensajes.
  void aviso(int nivel, QString clave, QString a1, QString a2);

private:
  QWidget * construirCruceta();
  /// Los tres giros, en la misma rejilla del pad para que queden a la misma
  /// altura que sus filas.
  void anadirRotaciones(QGridLayout * rej);
  QWidget * construirJuntas();
  /// Un boton de jog: pide `jog <signo><eje>` y ya esta.
  QPushButton * botonJog(const QString & etiqueta, const QString & eje);
  /// El boton mas pequeno de las juntas: van seis pares y ademas su casilla.
  QPushButton * botonJunta(const QString & etiqueta, const QString & eje);
  /// El apartado de metas: ir a un punto, escrito o ensenado.
  QWidget * construirMetas();
  /// La columna de la izquierda: como se va.
  void anadirCamino(QGridLayout * rej);
  /// La del medio: adonde.
  void anadirCoordenadas(QGridLayout * rej);
  /// La de la derecha: los puntos de la sesion y los dos botones.
  void anadirPuntos(QGridLayout * rej);
  /// Guarda lo que hay en las casillas en el primer hueco libre.
  void guardarPunto();
  /// Como se llama un espacio de trabajo, para el registro.
  static QString nombreEspacio(int cual);
  /// Vuelca un punto guardado a las casillas, y vuelve a su espacio.
  void ponerPunto(int hueco);
  /// Rehace la lista con los huecos ocupados.
  void rehacerPuntos();
  /// Como se llama un hueco, para la lista y para el registro.
  static QString nombrePunto(int hueco);
  /// El hueco cuyo punto es exactamente lo que hay escrito, o -1.
  int puntoQueCuadra() const;
  /// Manda la meta escrita en las casillas.
  void mandarMeta();
  /// Copia la lectura de ahora a las casillas, para partir de donde se esta.
  void tomarActual();
  /// El HOME redondo del centro del pad.
  QPushButton * botonHome();
  void mandarPaso();
  /// Salta al valor de la lista mas cercano a multiplicar por `factor`.
  void escalarPaso(double factor);
  /// Reescribe los dos desplegables: la lista angular cambia con la unidad.
  void rehacerPasos();

  Puente * puente_ {nullptr};

  /// Anclado arriba, fuera del scroll. Ver la cabecera del fichero.
  PanelModo * modo_ {nullptr};
  PanelCoordenadas * coords_ {nullptr};
  QGroupBox * g_jog_ {nullptr};
  QGroupBox * g_metas_ {nullptr};

  QPushButton * home_pad_ {nullptr};

  // --- metas
  QVector<QLineEdit *> meta_pos_;      // X, Y, Z en mm
  QVector<QLineEdit *> meta_ori_;      // R, P, Y en la unidad de ahora
  QRadioButton * meta_ptp_ {nullptr};
  QRadioButton * meta_lin_ {nullptr};
  QPushButton * meta_tomar_ {nullptr};
  QPushButton * meta_ir_ {nullptr};
  QPushButton * meta_clear_ {nullptr};
  QRadioButton * meta_circ_ {nullptr};
  QLineEdit * meta_radio_ {nullptr};
  QLineEdit * meta_angulo_ {nullptr};
  QPushButton * meta_giro_ {nullptr};
  bool arco_horario_ {false};
  QLabel * e_circ_r_ {nullptr};
  QLabel * e_circ_a_ {nullptr};
  SinRueda * puntos_ {nullptr};
  QPushButton * meta_guardar_ {nullptr};
  QPushButton * meta_borrar_ {nullptr};

  /// Un punto de la sesion.
  /**
   * EL PUNTO PERTENECE A SU ESPACIO. Se guardan los numeros tal como se
   * escribieron y ADEMAS en que espacio se escribieron; al cargarlo se vuelve a
   * ese espacio y las cifras significan otra vez lo mismo. Es lo que hace util
   * un espacio relativo: si se vuelve a marcar el cero porque el utillaje se
   * movio, el punto se mueve con el, que es justo lo que se queria al medirlo
   * desde ahi.
   *
   * Los angulos van en grados y no dependen del espacio: marcar un cero
   * traslada el origen, no gira nada.
   *
   * `tiene` conserva las casillas en blanco. Un punto puede ser parcial -- "la
   * X a 150 y lo demas donde este" es una meta entera -- y guardarlo relleno
   * inventaria cinco numeros que nadie pidio.
   */
  struct PuntoGuardado
  {
    bool usado {false};
    int espacio {0};
    bool tiene[6] {false, false, false, false, false, false};
    double valor[6] {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  };
  static constexpr int kMaxPuntos = 10;
  PuntoGuardado punto_[kMaxPuntos];

  /// Como se escribe una componente de un punto en las casillas.
  /**
   * Va aqui abajo y no con las demas porque necesita PuntoGuardado, y el tipo se
   * declara en esta misma seccion: en C++ el orden manda dentro de la clase.
   */
  QString escrita(const PuntoGuardado & p, int i) const;
  /// La ultima lectura, para el boton de tomar la actual. Viene EN CRUDO
  /// desde la base, como la que pinta el panel de coordenadas.
  LecturaTcp ultimo_tcp_;
  /// El origen del espacio activo, en mm. Lo que hay que restarle a la lectura
  /// para que salga el mismo numero que se lee arriba.
  double origen_meta_[3] {0.0, 0.0, 0.0};
  /// En que espacio se esta ahora, para saber en cual se guarda un punto.
  int espacio_meta_ {0};
  bool origen_puesto_meta_ {false};
  /// El espacio que se pidio al cargar un punto, mientras no llegue el estado
  /// que lo confirme. -1 cuando no hay ninguno pendiente.
  int espacio_pedido_ {-1};
  QString punto_pedido_;
  /// Cuantos estados han llegado sin que el cambio se vea. Un cambio que no
  /// ocurre no avisa por si solo, y quedarse callado dejaria unas casillas
  /// diciendo numeros de otra referencia.
  int esperas_espacio_ {0};
  QLabel * e_paso_ {nullptr};
  /// Pasos de una LISTA, no de una casilla libre. Un paso que la maquina no
  /// puede dar es una pantalla que miente, y con una casilla libre se teclea
  /// cualquiera. Ver el constructor.
  SinRueda * paso_mm_ {nullptr};
  SinRueda * paso_deg_ {nullptr};
  std::vector<double> pasos_mm_;
  std::vector<double> pasos_deg_;
  QPushButton * por10_ {nullptr};
  QPushButton * entre10_ {nullptr};
  /// Grados o radianes, para TODA la ventana. Vive con los pasos porque es
  /// donde se teclea un angulo por primera vez.
  QPushButton * unidad_ {nullptr};
  /// El paso angular SIEMPRE en grados. La casilla ensena lo que toque, pero
  /// el numero de verdad se guarda en una sola unidad: reconvertir desde la
  /// casilla cada vez iria acumulando el redondeo de ida y vuelta.
  double paso_deg_grados_ {1.0};
  double paso_mm_valor_ {1.0};
  std::vector<QLineEdit *> juntas_casilla_;

  // El grupo de metas se retiro para rehacerlo; hoy solo dice que ira ahi. El
  // vocabulario que va a usar (`move` y `goto`) esta hecho y probado en
  // input_router, asi que lo que se rehace es la forma de pedirlo, no lo que
  // se pide.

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
