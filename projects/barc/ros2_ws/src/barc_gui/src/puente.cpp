#include "barc_gui/puente.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include <QDesktopServices>
#include <QUrl>

namespace barc_gui
{

namespace
{
// El mismo enclavado que usa el resto del sistema para lo que hay que poder
// leer al llegar tarde: quien abra despues se entera igual de lo que ya pasaba.
rclcpp::QoS enclavado()
{
  rclcpp::QoS qos(rclcpp::KeepLast(1));
  qos.reliable().transient_local();
  return qos;
}
}  // namespace

Puente::Puente(const rclcpp::NodeOptions & opciones)
{
  // Sin esto, una senal que cruza de hilo se descarta con un aviso y el panel
  // se queda quieto sin que nada explote. En Python no hacia falta.
  qRegisterMetaType<barc_interfaces::msg::SystemState::ConstSharedPtr>(
    "barc_interfaces::msg::SystemState::ConstSharedPtr");
  qRegisterMetaType<barc_interfaces::msg::EventLog::ConstSharedPtr>(
    "barc_interfaces::msg::EventLog::ConstSharedPtr");
  qRegisterMetaType<barc_interfaces::msg::ActiveAlarms::ConstSharedPtr>(
    "barc_interfaces::msg::ActiveAlarms::ConstSharedPtr");
  qRegisterMetaType<barc_gui::LecturaJuntas>("barc_gui::LecturaJuntas");
  qRegisterMetaType<barc_gui::LecturaNodos>("barc_gui::LecturaNodos");
  qRegisterMetaType<barc_gui::LecturaTcp>("barc_gui::LecturaTcp");
  qRegisterMetaType<barc_gui::EstadoPuerto>("barc_gui::EstadoPuerto");

  nodo_ = std::make_shared<rclcpp::Node>("barc_gui", opciones);

  // Relative, like input_router's own clients: resolved against this node's
  // namespace, the door and the translator are found inside one as well as
  // outside it.
  nodo_->declare_parameter<std::string>("action_service", "input_router/ui_action");
  nodo_->declare_parameter<double>("state_timeout", 3.0);
  nodo_->declare_parameter<std::string>("language", "es");
  nodo_->declare_parameter<std::string>("arm_network", "BrazoNet");
  // Como se apaga y se reinicia esta instalacion. Vacios: no se ofrece. Una
  // instalacion que no ha dicho como se apaga no debe ser adivinada.
  nodo_->declare_parameter<std::string>("stop_command", "");
  nodo_->declare_parameter<std::string>("restart_command", "");
  nodo_->declare_parameter<std::string>("gazebo_gui_command", "");
  // LOS PASOS QUE SE OFRECEN, y solo esos. Un paso continuo deja pedir 0.01 mm
  // y este brazo no lo da: un micropaso de J1 -- la de menor reduccion y mayor
  // palanca -- mueve la punta 0.45 mm suponiendo 1/8 de microstepping. La
  // estimacion completa esta en el README de arm_description.
  //
  // Son parametros porque el 1/8 es una SUPOSICION: nadie ha fijado todavia el
  // microstepping de los DM542, y el dia que se fije la lista cambia sin tocar
  // codigo. El angular arranca en 0.25 por J6, que va directa y resuelve 0.225
  // por micropaso.
  nodo_->declare_parameter<std::vector<double>>(
    "jog_steps_mm", {0.5, 1.0, 5.0, 10.0, 50.0, 100.0});
  nodo_->declare_parameter<std::vector<double>>(
    "jog_steps_deg", {0.25, 0.5, 1.0, 5.0, 10.0, 45.0, 90.0});
  nodo_->declare_parameter<std::string>("translate_service", "barc_translator/translate");
  // De donde a donde se mide la punta. Parametros porque el banco y el
  // simulador pueden no llamar igual a sus marcos.
  nodo_->declare_parameter<std::string>("base_frame", "base_link");
  // El nombre sale del URDF tal cual esta escrito ahi, erratas incluidas: es
  // el nombre real del marco, y "corregirlo" aqui lo dejaria sin encontrar.
  nodo_->declare_parameter<std::string>("tcp_frame", "end_efector");
  // Cada cuanto se repinta lo continuo. 10 Hz: por encima no se aprecia, y por
  // debajo se nota el salto al mover el brazo.
  nodo_->declare_parameter<double>("readout_rate", 10.0);
  nodo_->declare_parameter<double>("heartbeat_timeout", 5.0);

  espera_estado_ = nodo_->get_parameter("state_timeout").as_double();
  espera_latido_ = nodo_->get_parameter("heartbeat_timeout").as_double();
  marco_base_ = nodo_->get_parameter("base_frame").as_string();
  marco_tcp_ = nodo_->get_parameter("tcp_frame").as_string();
  red_ = QString::fromStdString(nodo_->get_parameter("arm_network").as_string());
  parar_ = QString::fromStdString(nodo_->get_parameter("stop_command").as_string());
  reiniciar_ = QString::fromStdString(nodo_->get_parameter("restart_command").as_string());
  gazebo_ = QString::fromStdString(nodo_->get_parameter("gazebo_gui_command").as_string());
  pasos_mm_ = nodo_->get_parameter("jog_steps_mm").as_double_array();
  pasos_deg_ = nodo_->get_parameter("jog_steps_deg").as_double_array();

  const QString codigo_idioma =
    QString::fromStdString(nodo_->get_parameter("language").as_string());
  if (codigo_idioma == QLatin1String("en")) {
    idioma_inicial_ = Idioma::EN;
    idioma_ = Idioma::EN;
  } else if (codigo_idioma != QLatin1String("es")) {
    RCLCPP_WARN(nodo_->get_logger(),
      "idioma '%s' desconocido; se usa 'es'", qUtf8Printable(codigo_idioma));
  }

  sub_estado_ = nodo_->create_subscription<Estado>(
    "/system_state", enclavado(),
    [this](Estado::ConstSharedPtr msg) {alRecibirEstado(msg);});

  sub_evento_ = nodo_->create_subscription<Evento>(
    "/ui/event_log", 50,
    [this](Evento::ConstSharedPtr msg) {alRecibirEvento(msg);});

  // Enclavado: quien abra despues se entera igual de lo que ya estaba
  // levantado.
  sub_alarmas_ = nodo_->create_subscription<Alarmas>(
    "/active_alarms", enclavado(),
    [this](Alarmas::ConstSharedPtr msg) {emit alarmasCambiaron(msg);});

  sub_fallo_ = nodo_->create_subscription<barc_interfaces::msg::ArmFault>(
    "/arm_fault", 10,
    [this](barc_interfaces::msg::ArmFault::ConstSharedPtr msg) {
      fallo_brazo_ = (msg->fault != barc_interfaces::msg::ArmFault::FAULT_NONE)
      ? msg : nullptr;
    });

  sub_latido_ = nodo_->create_subscription<barc_interfaces::msg::Heartbeat>(
    "/node_heartbeat", 20,
    [this](barc_interfaces::msg::Heartbeat::ConstSharedPtr msg) {
      latidos_[QString::fromStdString(msg->node)] =
      Latido{ahora(), msg->status, QString::fromStdString(msg->detail)};
    });

  sub_juntas_ = nodo_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10,
    [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {juntas_ = msg;});

  // Por donde se habla con el brazo. Enclavado como /system_state: quien abre
  // despues de que link_manager publicase se entera igual del puerto puesto,
  // y con otra QoS la suscripcion no recibiria nada sin avisar. De aqui sale
  // tambien el titulo -- BARC Sim con el simulador, BARC con el resto --, que
  // antes decidia un parametro de arranque: el programa ya no distingue
  // simulador y brazo real al arrancar, lo decide el puerto (D15).
  sub_puerto_ = nodo_->create_subscription<barc_interfaces::msg::LinkState>(
    "/link_state", enclavado(),
    [this](barc_interfaces::msg::LinkState::ConstSharedPtr msg) {
      alRecibirPuerto(*msg);
    });

  // Con el reloj de pared del nodo, que nunca salta: lo que salta es el del
  // puerto, y de eso se encarga el vaciado al cambiar de sesion (D16).
  tf_ = std::make_shared<tf2_ros::Buffer>(nodo_->get_clock());
  tf_oyente_ = std::make_shared<tf2_ros::TransformListener>(*tf_, nodo_);

  cli_accion_ = nodo_->create_client<barc_interfaces::srv::TriggerAction>(
    nodo_->get_parameter("action_service").as_string());
  cli_traducir_ = nodo_->create_client<barc_interfaces::srv::Translate>(
    nodo_->get_parameter("translate_service").as_string());

  temporizador_cola_ = nodo_->create_wall_timer(
    std::chrono::milliseconds(50), [this]() {vaciarCola();});
  temporizador_conexion_ = nodo_->create_wall_timer(
    std::chrono::milliseconds(500), [this]() {vigilarConexion();});

  const double hz = std::max(1.0, nodo_->get_parameter("readout_rate").as_double());
  temporizador_lecturas_ = nodo_->create_wall_timer(
    std::chrono::milliseconds(static_cast<int>(1000.0 / hz)),
    [this]() {emitirLecturas();});
  temporizador_traducciones_ = nodo_->create_wall_timer(
    std::chrono::milliseconds(200), [this]() {vaciarTraducciones();});
}

EstadoPuerto Puente::convertirPuerto(const barc_interfaces::msg::LinkState & msg)
{
  // Copiar y no traducir: los enum de EstadoPuerto llevan los valores de
  // LinkState, y los textos ya vienen redactados por link_manager.
  EstadoPuerto e;
  e.puerto = msg.port;
  e.fase = msg.phase;
  e.intento = msg.attempt;
  e.max_intentos = msg.max_attempts;
  e.detalle = QString::fromStdString(msg.detail);
  e.opcion_activa = QString::fromStdString(msg.active_option);
  for (int i = 0; i < EstadoPuerto::kPuertos; ++i) {
    const auto & p = msg.ports[i];
    e.disponible[i] = p.available;
    e.motivo[i] = QString::fromStdString(p.unavailable_reason);
    e.por_defecto[i] = QString::fromStdString(p.default_label);
    e.ayuda[i] = QString::fromStdString(p.help);
    for (const auto & o : p.options) {
      OpcionPuerto op;
      op.valor = QString::fromStdString(o.value);
      op.texto = QString::fromStdString(o.text);
      op.disponible = o.available;
      op.motivo = QString::fromStdString(o.unavailable_reason);
      op.senal_dbm = o.signal_dbm;
      e.opciones[i].push_back(op);
    }
  }
  // Solo el simulador tiene carpeta: la de los mundos propios.
  e.carpeta = QString::fromStdString(
    msg.ports[EstadoPuerto::indice(EstadoPuerto::SIM)].folder);
  return e;
}

void Puente::alRecibirPuerto(const barc_interfaces::msg::LinkState & msg)
{
  const EstadoPuerto puerto = convertirPuerto(msg);
  {
    std::lock_guard<std::mutex> cerrojo(puerto_mutex_);
    puerto_ = puerto;
  }
  // Se compara si CAMBIA, no si sube: un link_manager que se reinicia vuelve a
  // contar desde 0, y eso tambien es otra sesion. La primera lectura con 0 no
  // cambia nada, porque aun no hubo ninguna.
  const bool sesion_nueva = (msg.session != sesion_);
  const bool sale_de_conectado =
    (fase_ == EstadoPuerto::CONECTADO && msg.phase != EstadoPuerto::CONECTADO);
  if (sesion_nueva || sale_de_conectado) {
    vaciarLecturas();
  }
  sesion_ = msg.session;
  fase_ = msg.phase;
  // La sesion antes que la fase: las dos cruzan por la cola de Qt, en orden, y
  // la vista tiene que reiniciar su tiempo antes de volver a pintar el modelo.
  if (sesion_nueva) {
    emit sesionNueva();
  }
  emit puertoCambio(puerto);
}

void Puente::vaciarLecturas()
{
  // Las transformadas estaticas sobreviven al clear(): tf2 las guarda en una
  // StaticCache cuyo clearList() no hace nada, y conviene, porque /tf_static
  // esta enclavado y no se republica. Lo que se vacia es lo dinamico, que el
  // puerto nuevo vuelve a llenar en cuanto publica.
  tf_->clear();
  juntas_.reset();
  fallo_brazo_.reset();
}

EstadoPuerto Puente::puerto() const
{
  std::lock_guard<std::mutex> cerrojo(puerto_mutex_);
  return puerto_;
}

void Puente::abrirCarpetaMundos()
{
  const QString carpeta = puerto().carpeta;
  if (carpeta.isEmpty()) {
    // Sin /link_state todavia no se sabe donde esta: no se adivina.
    RCLCPP_WARN(nodo_->get_logger(),
      "carpeta de mundos: link_manager no ha publicado ninguna");
    return;
  }
  if (!QDesktopServices::openUrl(QUrl::fromLocalFile(carpeta))) {
    RCLCPP_WARN(nodo_->get_logger(),
      "no pude abrir %s en el explorador de archivos", qUtf8Printable(carpeta));
  }
}

double Puente::segundosSinEstado() const
{
  // Negativo cuando nunca llego ninguno. Es distinto de "hace mucho": la barra
  // dice cosas distintas, y son distintas.
  if (!hubo_conexion_) {
    return -1.0;
  }
  return ahora() - ultimo_estado_;
}

void Puente::emitirLecturas()
{
  emit juntasCambiaron(lecturaJuntas());
  emit tcpCambio(lecturaTcp());
  emit nodosCambiaron(lecturaNodos());
}

LecturaJuntas Puente::lecturaJuntas() const
{
  LecturaJuntas fuera;
  // Fuera de CONNECTED, guiones (D16, E-17): no se habla con el brazo, y lo
  // que llegue mientras se cierra el puerto no es suyo de ahora.
  if (fase_ != EstadoPuerto::CONECTADO) {
    return fuera;
  }
  auto msg = juntas_;
  if (!msg || msg->name.empty()) {
    return fuera;
  }
  // Se corta por el mas corto: si por lo que sea llegasen menos posiciones que
  // nombres, se muestran las que hay en vez de reventar.
  const size_t n = std::min(msg->name.size(), msg->position.size());
  auto fallo = fallo_brazo_;
  for (size_t i = 0; i < n; ++i) {
    LecturaJunta j;
    j.nombre = QString::fromStdString(msg->name[i]);
    j.grados = msg->position[i] * 180.0 / M_PI;
    // Solo si el brazo hablo de ESTA junta. Dejarlo a falso no dice "buena",
    // dice "nadie ha dicho nada de ella".
    if (fallo && fallo->joint == msg->name[i]) {
      j.hay_fallo = true;
      j.fallo = fallo->fault;
    }
    fuera.push_back(j);
  }
  return fuera;
}

LecturaNodos Puente::lecturaNodos() const
{
  LecturaNodos fuera;
  const double t_ahora = ahora();
  // El mapa ya viene ordenado por nombre, que es como hay que ensenarlo: una
  // lista que se reordena sola cada vez que llega un latido no se puede leer.
  for (const auto & par : latidos_) {
    LecturaNodo n;
    n.nombre = par.first;
    n.estado = par.second.estado;
    n.detalle = par.second.detalle;
    n.vivo = (t_ahora - par.second.visto) <= espera_latido_;
    fuera.push_back(n);
  }
  return fuera;
}

LecturaTcp Puente::lecturaTcp() const
{
  LecturaTcp fuera;
  // Lo mismo que las juntas: sin CONNECTED no hay punta que medir.
  if (fase_ != EstadoPuerto::CONECTADO) {
    return fuera;
  }
  geometry_msgs::msg::TransformStamped tr;
  try {
    tr = tf_->lookupTransform(marco_base_, marco_tcp_, tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    // Normal al arrancar, mientras el buffer se llena, y normal tambien si
    // nadie publica TF. No es un fallo que reportar: la pantalla ensena
    // guiones y ya se ve.
    return fuera;
  }
  const auto & p = tr.transform.translation;
  const auto & r = tr.transform.rotation;

  // Cuaternion a roll/pitch/yaw a mano, para no arrastrar otra libreria por
  // seis lineas de trigonometria.
  const double sinr = 2.0 * (r.w * r.x + r.y * r.z);
  const double cosr = 1.0 - 2.0 * (r.x * r.x + r.y * r.y);
  const double sinp = 2.0 * (r.w * r.y - r.z * r.x);
  const double siny = 2.0 * (r.w * r.z + r.x * r.y);
  const double cosy = 1.0 - 2.0 * (r.y * r.y + r.z * r.z);
  const double grados = 180.0 / M_PI;

  fuera.valida = true;
  fuera.referencia = QString::fromStdString(marco_base_);
  fuera.x = p.x * 1000.0;
  fuera.y = p.y * 1000.0;
  fuera.z = p.z * 1000.0;
  fuera.rx = std::atan2(sinr, cosr) * grados;
  // Acotado antes del asin: un cuaternion con ruido de redondeo puede dar algo
  // como 1.0000001 y devolver NaN, que se pinta como "nan" en la pantalla.
  fuera.ry = std::asin(std::max(-1.0, std::min(1.0, sinp))) * grados;
  fuera.rz = std::atan2(siny, cosy) * grados;
  return fuera;
}

QString Puente::texto(const QString & original)
{
  if (original.isEmpty()) {
    return original;
  }
  std::lock_guard<std::mutex> cerrojo(trad_mutex_);
  auto it = traducciones_.find({original, idioma_});
  if (it != traducciones_.end()) {
    return it->second;
  }
  por_traducir_.insert(original);
  return original;
}

void Puente::ponerIdioma(Idioma idioma)
{
  std::lock_guard<std::mutex> cerrojo(trad_mutex_);
  idioma_ = idioma;
}

void Puente::vaciarTraducciones()
{
  std::vector<std::string> lote;
  Idioma idioma;
  {
    std::lock_guard<std::mutex> cerrojo(trad_mutex_);
    if (traduciendo_ || por_traducir_.empty()) {
      return;
    }
    if (!cli_traducir_->service_is_ready()) {
      // Sin traductor no hay nada que esperar. Se sueltan las frases en vez de
      // acumularlas: si el nodo aparece mas tarde, la proxima pintada las
      // vuelve a pedir sola.
      por_traducir_.clear();
      return;
    }
    idioma = idioma_;
    for (const auto & frase : por_traducir_) {
      lote.push_back(frase.toStdString());
    }
    por_traducir_.clear();
    traduciendo_ = true;
  }

  auto solicitud = std::make_shared<barc_interfaces::srv::Translate::Request>();
  solicitud->texts = lote;
  solicitud->language = (idioma == Idioma::EN) ? "en" : "es";

  cli_traducir_->async_send_request(
    solicitud,
    [this, lote, idioma](
      rclcpp::Client<barc_interfaces::srv::Translate>::SharedFuture futuro) {
      auto respuesta = futuro.get();
      {
        std::lock_guard<std::mutex> cerrojo(trad_mutex_);
        traduciendo_ = false;
        // El traductor devuelve tantas frases como se le dieron. Si no
        // cuadran, se descarta el lote entero: emparejar por posicion una
        // lista descuadrada pondria cada traduccion en la frase de al lado.
        if (!respuesta || respuesta->texts.size() != lote.size()) {
          return;
        }
        for (size_t i = 0; i < lote.size(); ++i) {
          traducciones_[{QString::fromStdString(lote[i]), idioma}] =
          QString::fromStdString(respuesta->texts[i]);
        }
      }
      emit traduccionesListas();
    });
}

double Puente::ahora() const
{
  return static_cast<double>(nodo_->get_clock()->now().nanoseconds()) / 1e9;
}

void Puente::alRecibirEstado(Estado::ConstSharedPtr msg)
{
  ultimo_estado_ = ahora();
  if (!conectado_) {
    conectado_ = true;
    hubo_conexion_ = true;
    emit conexionCambio(true);
    // Una linea propia al conectar. /ui/event_log no esta enclavado, asi que
    // una interfaz que abre despues del sistema encuentra el panel en blanco y
    // no sabe si es que no hay nada o que no llega nada.
    lineaLocal(0, "log_conectado");
  }
  emit estadoRecibido(msg);
}

void Puente::alRecibirEvento(Evento::ConstSharedPtr msg)
{
  emit eventoRecibido(msg);
}

void Puente::vigilarConexion()
{
  // /system_state se republica con un latido precisamente para que su ausencia
  // se pueda notar. Sin esto, el ultimo mensaje se quedaria en pantalla para
  // siempre y el operador estaria leyendo una maquina que ya no esta.
  if (!conectado_) {
    return;
  }
  if (ahora() - ultimo_estado_ > espera_estado_) {
    conectado_ = false;
    lineaLocal(2, "log_sin_estado");
    emit conexionCambio(false);
  }
}

void Puente::pedir(const QString & accion, const QString & argumento)
{
  std::lock_guard<std::mutex> cerrojo(cola_mutex_);
  cola_.emplace_back(accion, argumento);
}

void Puente::vaciarCola()
{
  for (;;) {
    std::pair<QString, QString> peticion;
    {
      std::lock_guard<std::mutex> cerrojo(cola_mutex_);
      if (cola_.empty()) {
        return;
      }
      peticion = cola_.front();
      cola_.pop_front();
    }

    if (!cli_accion_->service_is_ready()) {
      lineaLocal(2, "log_sin_router");
      continue;
    }

    auto solicitud = std::make_shared<barc_interfaces::srv::TriggerAction::Request>();
    solicitud->action = peticion.first.toStdString();
    solicitud->argument = peticion.second.toStdString();

    const QString accion = peticion.first;
    cli_accion_->async_send_request(
      solicitud,
      [this, accion](
        rclcpp::Client<barc_interfaces::srv::TriggerAction>::SharedFuture futuro) {
        auto respuesta = futuro.get();
        if (!respuesta) {
          lineaLocal(1, "log_sin_respuesta", accion);
        } else if (!respuesta->success) {
          // El motivo lo redacta input_router, que es quien sabe por que dijo
          // que no. Aqui solo se enmarca.
          lineaLocal(1, "log_rechazo", accion,
            QString::fromStdString(respuesta->message));
        }
      });
  }
}

void Puente::lineaLocal(int nivel, const std::string & clave,
  const QString & a1, const QString & a2)
{
  // Viaja como clave y no como texto, para que el panel la vuelva a redactar en
  // el otro idioma. Redactarla aqui la congelaria en el idioma que hubiera
  // cuando ocurrio.
  emit lineaPropia(nivel, QString::fromStdString(clave), a1, a2);
}

}  // namespace barc_gui
