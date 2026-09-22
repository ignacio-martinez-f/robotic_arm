// La pestana de estado: como esta el brazo, y donde.
//
// Cinco recuadros y un interruptor, en este orden: que hace (el modo, que vive
// en ventana.hpp por ser tambien el banner), que hay que atender, si contesta,
// donde esta la punta, donde esta cada junta, y -- solo si se pide -- quien
// esta vivo.
//
// Ese orden no es estetico. Este menu responde "como esta el brazo"; donde
// esta es secundario aqui, y el diagnostico por nodos es util cuando algo va
// mal y ruido el resto del tiempo, asi que va detras de un interruptor en vez
// de fuera del programa.

#ifndef BARC_GUI__PANELES_ESTADO_HPP_
#define BARC_GUI__PANELES_ESTADO_HPP_

#include <vector>

#include <QDialog>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>

#include <barc_interfaces/msg/alarm.hpp>
#include <barc_interfaces/msg/system_state.hpp>

#include "barc_gui/lecturas.hpp"
#include "barc_gui/puente.hpp"

namespace barc_gui
{

class Pulsable;   // en ventana.hpp

/// Los tres sistemas son los que definen JogStep y Waypoint.
/**
 * Si aqui se leyesen de otra manera, la pantalla y el brazo estarian hablando
 * de puntos distintos.
 */
enum class Sistema {Cartesiano, Cilindrico, Esferico};

/// Donde esta la punta. Una linea, y en coordenadas de maquina.
/**
 * Compacta a proposito: en este menu interesa saber DONDE esta, no operar con
 * ello. Elegir marco y sistema de coordenadas es del menu de movimiento, que es
 * quien va a usarlos -- tenerlos aqui invitaba a cambiarlos sin querer y dejaba
 * los numeros significando otra cosa sin que nada lo anunciase.
 */
class PanelPosicion : public QGroupBox
{
  Q_OBJECT

public:
  PanelPosicion();
  /// Devuelve la misma linea que pinta, para que la esquina no la recalcule.
  QString mostrar(const LecturaTcp & tcp);
  /// Bajo que marco y en que sistema se estan leyendo los numeros.
  /**
   * Aqui NO se elige: se ensena. Elegir es del menu de movimiento, que es quien
   * va a usarlos. Tenerlo como desplegable en esta pestana invitaba a cambiarlo
   * sin querer y dejaba los numeros de al lado significando otra cosa sin que
   * nada lo anunciase -- paso usandolo. Ensenarlo si hace falta: sin la
   * etiqueta, tres numeros a secas no dicen respecto a que estan medidos.
   */
  void ponerModo(bool relativo, Sistema sistema);
  /// El cero de trabajo, que lo pone el SISTEMA y no esta ventana: aqui se
  /// resta y nada mas. `puesto` distingue "el cero esta en el origen" de "no
  /// hay cero", que son cosas distintas y se leen igual si solo miras tres
  /// numeros.
  void ponerOrigen(double x, double y, double z, bool puesto);
  /// El cero maquina: donde cae la punta con las juntas en su cero. Es lo que
  /// MPos toma por origen, y no el origen de base_link -- ese esta dentro de
  /// la maquina y el brazo no puede ir ahi.
  void ponerCeroMaquina(double x, double y, double z);
  void retraducir();

private:
  QString componer(double x, double y, double z) const;

  QLabel * e_maquina_ {nullptr};
  QLabel * linea_ {nullptr};
  QLabel * e_trabajo_ {nullptr};
  QLabel * trabajo_ {nullptr};
  QLabel * e_base_ {nullptr};
  QLabel * base_ {nullptr};
  QLabel * nota_ {nullptr};
  QLabel * modo_ {nullptr};
  LecturaTcp ultima_;
  bool relativo_ {false};
  Sistema sistema_ {Sistema::Cartesiano};
  double origen_[3] {0.0, 0.0, 0.0};
  bool origen_puesto_ {false};
  double maquina_[3] {0.0, 0.0, 0.0};
};

/// Donde esta cada junta, y que dice el brazo de su encoder.
/**
 * POSICION, NO VELOCIDAD NI ESFUERZO. Gazebo publica las tres y el brazo real
 * solo puede reportar la primera; un panel que se llena en simulacion y se
 * vacia en el banco esta disenado contra la maquina equivocada.
 *
 * «ok» SIGNIFICA QUE NADIE HA DICHO NADA, no que se haya comprobado -- por eso
 * sale en gris y no en verde.
 */
class PanelJuntas : public QGroupBox
{
  Q_OBJECT

public:
  PanelJuntas();
  void actualizar(const LecturaJuntas & juntas);
  void retraducir();

private:
  struct Fila {QLabel * valor; QLabel * estado; QLabel * unidad;};
  Fila & fila(const QString & nombre);

  QGridLayout * rejilla_ {nullptr};
  QLabel * nota_ {nullptr};
  std::vector<QString> orden_;
  std::vector<Fila> filas_;
  LecturaJuntas ultimas_;
};

/// Quien esta vivo. Detras del interruptor de avanzado.
/**
 * Escuchar los latidos NO convierte esto en un segundo vigilante: aqui no se
 * juzga ni se alarma, solo se ensena. Quien decide si un nodo ausente es un
 * problema -- y con que severidad -- sigue siendo system_watchdog, y esta
 * ventana se entera por la alarma como todo el mundo.
 */
class PanelNodos : public QGroupBox
{
  Q_OBJECT

public:
  PanelNodos();
  void actualizar(const LecturaNodos & nodos);
  /// Lo ultimo que se supo, para quien necesite la lista y no otra copia.
  const LecturaNodos & ultimos() const {return ultimos_;}
  void retraducir();

private:
  void pintar();

  QLabel * lineas_ {nullptr};
  LecturaNodos ultimos_;
};

/// Si el brazo contesta, bajo que marco se conduce, y que hacer si no.
/**
 * Sin enlace el sistema ya no autoriza nada -- de eso se encarga mode_manager,
 * no esta ventana -- asi que aqui no hace falta bloquear nada: hace falta DECIR
 * COMO ARREGLARLO. En el brazo real es normal empezar sin enlace, y no pide mas
 * accion que conectarse a su red y esperar.
 *
 * El texto depende de contra que se este hablando. En el simulador un enlace
 * caido significa que Gazebo se fue, y mandar ahi al operador a buscar un WiFi
 * seria mandarle a por algo que no existe.
 */
class PanelEnlace : public QGroupBox
{
  Q_OBJECT

public:
  PanelEnlace(const QString & despliegue, const QString & red);
  void actualizar(const barc_interfaces::msg::SystemState & estado);
  void desconectado();
  void edad(double segundos);
  void retraducir();

private:
  QString comoConectar() const;

  QLabel * enlace_ {nullptr};
  QLabel * boton_ {nullptr};
  QLabel * marco_ {nullptr};
  QLabel * edad_ {nullptr};
  QLabel * como_ {nullptr};
  QString despliegue_;
  QString red_;
  bool hay_estado_ {false};
  barc_interfaces::msg::SystemState ultimo_;
};

/// Cuantas alarmas hay y de que gravedad. El detalle, al pulsar.
/**
 * Ocupa SIEMPRE el mismo sitio, tenga o no algo que decir. Un bloque que
 * aparece y desaparece hace crecer la ventana hasta salirse de la pantalla
 * justo cuando algo va mal, que es cuando menos falta hace ir persiguiendo
 * bordes.
 */
class PanelAlarmas : public QGroupBox
{
  Q_OBJECT

public:
  PanelAlarmas();
  void actualizar(const std::vector<barc_interfaces::msg::Alarm> & alarmas);
  void retraducir();

signals:
  void pulsada();

private:
  void pintar();

  Pulsable * cuenta_ {nullptr};
  QLabel * pista_ {nullptr};
  std::vector<barc_interfaces::msg::Alarm> alarmas_;
};

/// La burbuja: que hay levantado, con codigo, causa y remedio.
/**
 * NO ES MODAL, y no por comodidad. Un dialogo modal -- o uno con `Qt::Popup`,
 * que agarra el raton -- se come el primer clic que le llegue: el operador
 * pulsaria el paro y solo conseguiria cerrar esta ventana. Un paro a dos clics
 * no es un paro. Asi que esta se queda abierta, se puede mover, y no le quita
 * el primer clic a nadie.
 */
class DialogoAlarmas : public QDialog
{
  Q_OBJECT

public:
  DialogoAlarmas(QWidget * padre, Puente * puente, bool hay_reinicio);
  void mostrar(const std::vector<barc_interfaces::msg::Alarm> & alarmas);
  void retraducir();

signals:
  void borrarPedido();
  void reinicioPedido();

private:
  void pintar();

  Puente * puente_ {nullptr};
  QLabel * cuerpo_ {nullptr};
  QPushButton * borrar_ {nullptr};
  QPushButton * reiniciar_ {nullptr};
  QPushButton * cerrar_ {nullptr};
  std::vector<barc_interfaces::msg::Alarm> alarmas_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__PANELES_ESTADO_HPP_
