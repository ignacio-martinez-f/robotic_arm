// La mitad de ROS de la interfaz, y el unico sitio donde los dos mundos se
// tocan.
//
// Qt y rclcpp tienen cada uno su hilo y ninguno puede meter la mano en el otro.
// Todo lo que cruza esa linea va por una de dos vias y ninguna mas:
//
//     ROS  -> Qt    una senal de Qt, emitida desde el callback de ROS
//     Qt   -> ROS   una peticion en una cola, vaciada por un temporizador
//
// Las senales son seguras entre hilos por construccion: Qt las encola en el
// hilo de la GUI. La cola en el otro sentido existe por lo mismo al reves --
// TODA llamada a rclcpp ocurre en el hilo del executor, nunca en el de Qt.
// Llamar a rclcpp desde Qt parece funcionar y luego atasca el nodo bajo carga.
//
// LO QUE CAMBIA RESPECTO A LA VERSION DE PYTHON
//   Las senales que cruzan hilos necesitan que su tipo este registrado con
//   `qRegisterMetaType`, o Qt descarta la llamada con un aviso en tiempo de
//   ejecucion y el panel se queda quieto sin que nada explote. En Python no
//   hacia falta porque todo era `object`. Se registran en el constructor.
//
// REPORTA LO QUE EL SISTEMA DICE, NO LO QUE PIDIO
//   `ui_action` responde "despachado", no "hecho": las llamadas de detras no se
//   esperan, asi que un exito significa que la peticion salio. Una pantalla que
//   tomase eso por confirmacion ensenaria una ruta corriendo que fue rechazada
//   o -- la peligrosa -- diria DETENIDO por haber mandado un paro que no llego.
//
// UNA CONEXION ES UNA SESION (D16)
//   Esta interfaz no se reinicia con el puerto, y guarda cosas que dependen del
//   tiempo del puerto: el buffer de TF, las ultimas juntas, el ultimo fallo del
//   brazo. Un puerto nuevo es un reloj nuevo debajo de ella, y sin vaciarlas la
//   Posicion del TCP se quedaba en la pose de la sesion anterior mientras el
//   reloj nuevo no alcanzase al viejo (E-03 de la auditoria). Por eso, cuando
//   `session` de /link_state cambia, se vacian las tres y se emite
//   `sesionNueva`, que la vista usa para el `resetTime()` de RViz. Lo que es
//   una decision (paro, modo, ceros, herramienta) no vive aqui: vive en nodos
//   que tampoco se reinician, precisamente para sobrevivir.
//
//   Fuera de CONNECTED, ademas, las juntas y el TCP salen en guiones: lo que se
//   tuviera es de un brazo con el que ya no se habla, y ensenarlo como valido
//   es lo que decia E-17. Se vacia tambien al salir de CONNECTED, para no
//   guardar nada viejo ni un instante. Se eligio esto y no caducar las juntas
//   tras un segundo sin /joint_states: la caducidad no cubre el TCP (TF no
//   caduca solo, un lookup con tiempo 0 devuelve lo ultimo que tenga) y, en
//   Cerrar, Gazebo sigue publicando hasta que la pila baja, asi que durante
//   unos segundos la caducidad daria numeros que parecen vivos de un puerto
//   que ya se esta cerrando.

#ifndef BARC_GUI__PUENTE_HPP_
#define BARC_GUI__PUENTE_HPP_

#include <atomic>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>

#include <QObject>
#include <QString>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <barc_interfaces/msg/active_alarms.hpp>
#include <barc_interfaces/msg/arm_fault.hpp>
#include <barc_interfaces/msg/event_log.hpp>
#include <barc_interfaces/msg/heartbeat.hpp>
#include <barc_interfaces/msg/link_state.hpp>
#include <barc_interfaces/msg/system_state.hpp>
#include <barc_interfaces/srv/translate.hpp>
#include <barc_interfaces/srv/trigger_action.hpp>

#include "barc_gui/lecturas.hpp"
#include "barc_gui/textos.hpp"

namespace barc_gui
{

class Puente : public QObject
{
  Q_OBJECT

public:
  using Estado = barc_interfaces::msg::SystemState;
  using Evento = barc_interfaces::msg::EventLog;
  using Alarmas = barc_interfaces::msg::ActiveAlarms;

  explicit Puente(const rclcpp::NodeOptions & opciones = rclcpp::NodeOptions());

  rclcpp::Node::SharedPtr nodo() {return nodo_;}

  /// Pedir algo. Se llama desde el hilo de Qt y se ejecuta en el de ROS.
  /**
   * No devuelve nada a proposito. No hay respuesta que ensenar: un rechazo
   * llega al operador por el registro, y un exito llega porque el estado
   * cambia.
   */
  void pedir(const QString & accion, const QString & argumento = QString());

  /// Como se muestra `original` en el idioma de ahora.
  /**
   * Se llama desde el hilo de Qt, al pintar, asi que NO habla con ROS: mira la
   * cache y, si no esta, apunta la frase y devuelve el original. Cuando llegue
   * la traduccion se emite `traduccionesListas` y quien pinta vuelve a pintar.
   * Esperar aqui congelaria la ventana cada vez que el sistema dijese algo
   * nuevo.
   */
  QString texto(const QString & original);

  /// A que idioma se traduce lo ajeno de aqui en adelante.
  void ponerIdioma(Idioma idioma);

  /// Cuanto hace del ultimo estado, o negativo si nunca llego ninguno.
  double segundosSinEstado() const;

  QString redDelBrazo() const {return red_;}
  /// Lo ultimo que publico link_manager en /link_state, ya pasado a Qt.
  EstadoPuerto puerto() const;
  /// Abre la carpeta de mundos del simulador en el explorador de archivos.
  /**
   * Es lo unico del panel de enlace que NO pasa por la puerta (D15.2): abrir
   * una carpeta es cosa del escritorio, no del brazo. La ruta no se escribe
   * aqui: es la que link_manager publica en la entrada del simulador.
   */
  void abrirCarpetaMundos();
  /// El marco desde el que se mide, que es tambien el de la vista 3D.
  std::string marcoBase() const {return marco_base_;}
  /// El marco de la punta: donde se dibuja la terna de la herramienta.
  std::string marcoTcp() const {return marco_tcp_;}
  QString ordenParar() const {return parar_;}
  QString ordenReiniciar() const {return reiniciar_;}
  /// Como se abre la ventana del simulador. Vacia: no se ofrece.
  QString ordenGazebo() const {return gazebo_;}
  /// Los pasos de jog que se ofrecen. Vienen por parametro porque dependen de
  /// la maquina -- de la reduccion de cada junta y del microstepping -- y no
  /// de esta ventana.
  std::vector<double> pasosLineales() const {return pasos_mm_;}
  std::vector<double> pasosAngulares() const {return pasos_deg_;}
  Idioma idiomaInicial() const {return idioma_inicial_;}

  /// Si alguna vez llego estado. Distingue "aun no ha hablado nadie" de
  /// "hablo y dejo de hacerlo": la barra dice cosas distintas, y son distintas.
  bool huboConexion() const {return hubo_conexion_;}

signals:
  void estadoRecibido(barc_interfaces::msg::SystemState::ConstSharedPtr estado);
  void eventoRecibido(barc_interfaces::msg::EventLog::ConstSharedPtr evento);
  /// Emitida cuando lleva un rato sin oirse nada. La ventana tiene que poder
  /// decir "no lo se": ensenar IDLE porque no llego estado seria la pantalla
  /// inventandose la respuesta mas tranquilizadora que tiene.
  void conexionCambio(bool conectada);
  /// Una linea propia de la interfaz, con CLAVE y argumentos en vez de texto,
  /// para que se pueda volver a redactar al cambiar de idioma.
  void lineaPropia(int nivel, QString clave, QString arg1, QString arg2);
  void alarmasCambiaron(barc_interfaces::msg::ActiveAlarms::ConstSharedPtr alarmas);
  void juntasCambiaron(barc_gui::LecturaJuntas juntas);
  void tcpCambio(barc_gui::LecturaTcp tcp);
  void nodosCambiaron(barc_gui::LecturaNodos nodos);
  /// Llego traduccion nueva: quien pinta texto ajeno vuelve a pintar.
  void traduccionesListas();
  /// Cambio /link_state: por donde se habla con el brazo y como va.
  void puertoCambio(barc_gui::EstadoPuerto puerto);
  /// Cambio `session` en /link_state: empieza una sesion nueva (D16). Sale
  /// ANTES que el `puertoCambio` del mismo mensaje, y las dos van por la cola
  /// de Qt, asi que quien escuche las dos ve primero la sesion y luego la fase:
  /// la vista hace el `resetTime()` antes de volver a encender el modelo.
  void sesionNueva();

private:
  static EstadoPuerto convertirPuerto(const barc_interfaces::msg::LinkState & msg);
  void alRecibirPuerto(const barc_interfaces::msg::LinkState & msg);
  /// Olvida lo que depende del tiempo del puerto: TF, juntas y fallo.
  void vaciarLecturas();
  void alRecibirEstado(Estado::ConstSharedPtr msg);
  void alRecibirEvento(Evento::ConstSharedPtr msg);
  void vigilarConexion();
  void vaciarCola();
  void emitirLecturas();
  void vaciarTraducciones();
  LecturaJuntas lecturaJuntas() const;
  LecturaNodos lecturaNodos() const;
  LecturaTcp lecturaTcp() const;
  void lineaLocal(int nivel, const std::string & clave,
    const QString & a1 = QString(), const QString & a2 = QString());
  double ahora() const;

  rclcpp::Node::SharedPtr nodo_;
  rclcpp::Subscription<Estado>::SharedPtr sub_estado_;
  rclcpp::Subscription<Evento>::SharedPtr sub_evento_;
  rclcpp::Subscription<Alarmas>::SharedPtr sub_alarmas_;
  rclcpp::Subscription<barc_interfaces::msg::ArmFault>::SharedPtr sub_fallo_;
  rclcpp::Subscription<barc_interfaces::msg::Heartbeat>::SharedPtr sub_latido_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_juntas_;
  rclcpp::Subscription<barc_interfaces::msg::LinkState>::SharedPtr sub_puerto_;
  // Llega en el hilo de ROS y se lee desde el de Qt (la carpeta, al pulsar).
  mutable std::mutex puerto_mutex_;
  EstadoPuerto puerto_;
  // La sesion y la fase de la ultima /link_state. Solo se tocan en el hilo de
  // ROS (el callback y el temporizador de lecturas van en el mismo executor),
  // asi que no llevan cerrojo. Arrancan en "sin sesion" y SIN PUERTO, como
  // mode_manager: sin /link_state no se sabe nada del brazo que ensenar.
  uint32_t sesion_ {0};
  uint8_t fase_ {EstadoPuerto::SIN_PUERTO};
  rclcpp::Client<barc_interfaces::srv::Translate>::SharedPtr cli_traducir_;
  rclcpp::TimerBase::SharedPtr temporizador_lecturas_;
  rclcpp::TimerBase::SharedPtr temporizador_traducciones_;

  // TF se lee, no se calcula: el numero de la pantalla sale de la misma
  // transformada que usa el planificador, y no pueden discrepar sobre donde
  // esta el brazo.
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tf_oyente_;
  std::string marco_base_;
  std::string marco_tcp_;

  sensor_msgs::msg::JointState::ConstSharedPtr juntas_;
  barc_interfaces::msg::ArmFault::ConstSharedPtr fallo_brazo_;
  struct Latido {double visto; uint8_t estado; QString detalle;};
  std::map<QString, Latido> latidos_;
  double espera_latido_ {5.0};

  // La cache va por (texto, idioma): la misma frase en dos idiomas son dos
  // entradas, y cambiar de idioma no invalida lo ya traducido al otro.
  mutable std::mutex trad_mutex_;
  std::map<std::pair<QString, Idioma>, QString> traducciones_;
  std::set<QString> por_traducir_;
  bool traduciendo_ {false};
  Idioma idioma_ {Idioma::ES};
  rclcpp::Client<barc_interfaces::srv::TriggerAction>::SharedPtr cli_accion_;
  rclcpp::TimerBase::SharedPtr temporizador_cola_;
  rclcpp::TimerBase::SharedPtr temporizador_conexion_;

  std::mutex cola_mutex_;
  std::deque<std::pair<QString, QString>> cola_;

  bool conectado_ {false};
  // Estos dos los escribe el hilo de ROS (alRecibirEstado) y los lee el de Qt
  // (segundosSinEstado, huboConexion) una vez por lectura. Sin atomic era una
  // carrera de datos (E-27): en x86 no se veia, pero es comportamiento
  // indefinido. conectado_ no lo necesita: solo lo toca el executor.
  std::atomic<bool> hubo_conexion_ {false};
  std::atomic<double> ultimo_estado_ {0.0};
  double espera_estado_ {3.0};

  QString red_;
  QString parar_;
  QString reiniciar_;
  QString gazebo_;
  std::vector<double> pasos_mm_;
  std::vector<double> pasos_deg_;
  Idioma idioma_inicial_ {Idioma::ES};
};

}  // namespace barc_gui

Q_DECLARE_METATYPE(barc_interfaces::msg::SystemState::ConstSharedPtr)
Q_DECLARE_METATYPE(barc_interfaces::msg::EventLog::ConstSharedPtr)

#endif  // BARC_GUI__PUENTE_HPP_
