#include "barc_gui/paneles_estado.hpp"

#include <QApplication>
#include <QCursor>
#include <QFont>
#include <cmath>

#include "barc_gui/unidades.hpp"
#include <QHBoxLayout>
#include <QStringList>
#include <QVBoxLayout>

#include "barc_gui/ventana.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QProgressBar>
#include <QStandardItemModel>
#include <QToolButton>

namespace barc_gui
{

using Estado = barc_interfaces::msg::SystemState;
using Alarma = barc_interfaces::msg::Alarm;

namespace
{

// El gris de lo que acompana, el rojo de lo que para y el verde de lo que va.
// Estan aqui y no repartidos por el codigo para que dos paneles que dicen lo
// mismo no lo digan de dos colores.
const char kGris[] = "color: #888;";
const char kGrisChico[] = "color: #888; font-size: 8pt;";
const char kRojo[] = "color: #a4161a; font-weight: bold;";
const char kVerde[] = "color: #2d6a4f;";
// El ambar de lo que esta en marcha y aun no ha llegado: ni va ni falla.
const char kAmbar[] = "color: #a06000; font-weight: bold;";

/// La causa de una alarma y su clave de texto.
QString claveAlarma(uint8_t causa)
{
  switch (causa) {
    case Estado::ALARM_TILT: return QStringLiteral("al_tilt");
    case Estado::ALARM_JOINT_LIMIT: return QStringLiteral("al_limite");
    case Estado::ALARM_ENCODER_MISMATCH: return QStringLiteral("al_encoder");
    case Estado::ALARM_HOMING_FAILED: return QStringLiteral("al_homing");
    case Estado::ALARM_ROUTE_INVALID: return QStringLiteral("al_ruta");
    case Estado::ALARM_ENCODER_LOST: return QStringLiteral("al_enc_perdido");
    case Estado::ALARM_ENCODER_BUS: return QStringLiteral("al_enc_bus");
    case Estado::ALARM_DRIVER_FAULT: return QStringLiteral("al_driver");
    default: return QStringLiteral("al_otro");
  }
}

// La severidad y su color. Los numeros NO van ordenados por gravedad -- HALT es
// cero para que un campo sin rellenar pare el brazo -- asi que nunca se
// comparan con < ni >: se miran por nombre.
void severidad(uint8_t sev, QString * clave, QString * color)
{
  switch (sev) {
    case Estado::SEVERITY_NOTICE:
      *clave = QStringLiteral("sev_aviso"); *color = QStringLiteral("#d9a520"); return;
    case Estado::SEVERITY_BLOCK:
      *clave = QStringLiteral("sev_bloqueante"); *color = QStringLiteral("#a4161a"); return;
    case Estado::SEVERITY_HALT:
      *clave = QStringLiteral("sev_parada"); *color = QStringLiteral("#a4161a"); return;
    case Estado::SEVERITY_DEENERGISE:
      *clave = QStringLiteral("sev_corte"); *color = QStringLiteral("#6a040f"); return;
    default:
      *clave = QStringLiteral("sev_bloqueante"); *color = QStringLiteral("#a4161a"); return;
  }
}

/// Lo que el brazo dice del encoder de una junta.
/**
 * Sin fallo sale «ok» en GRIS, no en verde: gris es "sin noticias", y verde
 * afirmaria una comprobacion que no existe.
 */
void encoder(bool hay, uint8_t fallo, QString * clave, QString * color)
{
  using Fallo = barc_interfaces::msg::ArmFault;
  if (hay && fallo == Fallo::FAULT_ENCODER_LOST) {
    *clave = QStringLiteral("enc_perdido"); *color = QStringLiteral("#a4161a");
  } else if (hay && fallo == Fallo::FAULT_ENCODER_BUS) {
    *clave = QStringLiteral("enc_bus"); *color = QStringLiteral("#a4161a");
  } else if (hay && fallo == Fallo::FAULT_DRIVER) {
    *clave = QStringLiteral("enc_driver"); *color = QStringLiteral("#a06000");
  } else {
    *clave = QStringLiteral("enc_ok"); *color = QStringLiteral("#888888");
  }
}

void estadoNodo(uint8_t estado, QString * clave, QString * color)
{
  using Latido = barc_interfaces::msg::Heartbeat;
  switch (estado) {
    case Latido::STATUS_BUSY:
      *clave = QStringLiteral("nodo_ocupado"); *color = QStringLiteral("#1d4e89"); return;
    case Latido::STATUS_DEGRADED:
      *clave = QStringLiteral("nodo_degradado"); *color = QStringLiteral("#a06000"); return;
    default:
      *clave = QStringLiteral("nodo_ok"); *color = QStringLiteral("#2d6a4f"); return;
  }
}

/// Lo mismo que hace `<b>` en HTML, pero con el texto ya escapado.
/**
 * El detalle de una alarma lo redacta quien la levanto, y puede traer un `<`
 * de un limite o un `&` de cualquier sitio. Sin escapar, Qt se lo come como
 * marcado y la linea desaparece de la pantalla.
 */
QString escapar(const QString & texto)
{
  return texto.toHtmlEscaped();
}

}  // namespace

// ---------------------------------------------------------------- posicion
PanelPosicion::PanelPosicion()
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(2);

  // DOS lineas, como en la maquina que inspira esta pantalla: donde esta
  // respecto a la maquina, y donde esta respecto al cero de trabajo. Un
  // selector entre las dos obligaria a recordar cual esta puesto, y el numero
  // se lee igual de bien en los dos casos -- que es exactamente el problema.
  // Ensenar las dos hace ademas que PONER CERO se vea: la segunda linea se
  // pone a cero delante de quien lo pulso.
  auto * fila_m = new QHBoxLayout();
  fila_m->setSpacing(4);
  e_maquina_ = new QLabel(QStringLiteral("MPos"));
  e_maquina_->setStyleSheet(QStringLiteral("color: #888; font-size: 8pt;"));
  linea_ = new QLabel();
  linea_->setFont(mono(10));
  fila_m->addWidget(e_maquina_);
  fila_m->addWidget(linea_, 1);
  col->addLayout(fila_m);

  // Y una tercera: las coordenadas crudas, desde el origen de base_link. No
  // sirven para operar -- base_link esta dentro de la maquina y el brazo no
  // puede ir ahi -- pero son las que salen en TF, en los mensajes y en los
  // logs, asi que cuando algo no cuadra son las que hay que poder comparar.
  auto * fila_b = new QHBoxLayout();
  fila_b->setSpacing(4);
  e_base_ = new QLabel();
  e_base_->setStyleSheet(QStringLiteral("color: #888; font-size: 8pt;"));
  base_ = new QLabel();
  base_->setFont(mono(9));
  base_->setStyleSheet(QStringLiteral("color: #888;"));
  fila_b->addWidget(e_base_);
  fila_b->addWidget(base_, 1);

  auto * fila_t = new QHBoxLayout();
  fila_t->setSpacing(4);
  e_trabajo_ = new QLabel(QStringLiteral("WPos"));
  e_trabajo_->setStyleSheet(QStringLiteral("color: #888; font-size: 8pt;"));
  trabajo_ = new QLabel();
  trabajo_->setFont(mono(10));
  fila_t->addWidget(e_trabajo_);
  fila_t->addWidget(trabajo_, 1);
  col->addLayout(fila_t);
  col->addLayout(fila_b);

  // Bajo que marco y en que sistema se leen los numeros de arriba. Informativo:
  // lo elige el menu de movimiento, y aqui solo se dice cual salio elegido.
  modo_ = new QLabel();
  modo_->setStyleSheet(QLatin1String(kGrisChico));
  col->addWidget(modo_);

  nota_ = new QLabel();
  nota_->setStyleSheet(QLatin1String(kGrisChico));
  col->addWidget(nota_);

  retraducir();
}

void PanelPosicion::ponerModo(bool relativo, Sistema sistema)
{
  relativo_ = relativo;
  sistema_ = sistema;
  mostrar(ultima_);
}

void PanelPosicion::ponerOrigen(double x, double y, double z, bool puesto)
{
  if (origen_[0] == x && origen_[1] == y && origen_[2] == z &&
    origen_puesto_ == puesto)
  {
    return;
  }
  origen_[0] = x;
  origen_[1] = y;
  origen_[2] = z;
  origen_puesto_ = puesto;
  mostrar(ultima_);
}

void PanelPosicion::ponerCeroMaquina(double x, double y, double z)
{
  if (maquina_[0] == x && maquina_[1] == y && maquina_[2] == z) {
    return;
  }
  maquina_[0] = x;
  maquina_[1] = y;
  maquina_[2] = z;
  mostrar(ultima_);
}

QString PanelPosicion::componer(double x, double y, double z) const
{
  // Entra y sale en mm y grados.
  const double grados = 180.0 / M_PI;
  if (sistema_ == Sistema::Cilindrico) {
    return QStringLiteral("rho %1  phi %2  Z %3")
           .arg(std::hypot(x, y), 7, 'f', 1)
           .arg(std::atan2(y, x) * grados, 7, 'f', 1)
           .arg(z, 7, 'f', 1);
  }
  if (sistema_ == Sistema::Esferico) {
    return QStringLiteral("r %1  theta %2  phi %3")
           .arg(std::sqrt(x * x + y * y + z * z), 7, 'f', 1)
           .arg(std::atan2(std::hypot(x, y), z) * grados, 7, 'f', 1)
           .arg(std::atan2(y, x) * grados, 7, 'f', 1);
  }
  return QStringLiteral("X %1  Y %2  Z %3")
         .arg(x, 7, 'f', 1).arg(y, 7, 'f', 1).arg(z, 7, 'f', 1);
}

QString PanelPosicion::mostrar(const LecturaTcp & tcp)
{
  ultima_ = tcp;

  // La etiqueta del modo se pinta SIEMPRE, haya lectura o no: dice bajo que
  // convenio se leeran los numeros cuando lleguen, y eso no depende de que
  // hayan llegado.
  const QString cual = relativo_ ? T("coord_relativo") : T("coord_absoluto");
  QString sist;
  switch (sistema_) {
    case Sistema::Cilindrico: sist = T("sist_cilindrico"); break;
    case Sistema::Esferico: sist = T("sist_esferico"); break;
    default: sist = T("sist_cartesiano"); break;
  }
  modo_->setText(QStringLiteral("%1 · %2").arg(cual, sist));

  if (!tcp.valida) {
    linea_->setText(T("sin_dato"));
    trabajo_->setText(T("sin_dato"));
    base_->setText(T("sin_dato"));
    nota_->setText(T("sin_transformada"));
    return T("sin_dato");
  }

  // MPos se mide desde el CERO MAQUINA, no desde el origen de base_link. En
  // home marca tres ceros, que es lo que un operador espera de la posicion de
  // maquina; base_link esta en el eje de la cintura y no es un sitio al que el
  // brazo pueda ir.
  const QString maquina = componer(tcp.x - maquina_[0], tcp.y - maquina_[1],
    tcp.z - maquina_[2]);
  linea_->setText(maquina);
  base_->setText(componer(tcp.x, tcp.y, tcp.z));

  if (origen_puesto_) {
    trabajo_->setText(componer(tcp.x - origen_[0], tcp.y - origen_[1],
      tcp.z - origen_[2]));
    trabajo_->setStyleSheet(QString());
    nota_->setText(T("referido_a").arg(tcp.referencia));
  } else {
    // Sin cero puesto no se ensenan tres ceros: se dice que no hay cero. Tres
    // ceros son una posicion, y una posicion falsa es peor que un hueco.
    trabajo_->setText(T("sin_cero_puesto"));
    trabajo_->setStyleSheet(QStringLiteral("color: #888;"));
    nota_->setText(T("referido_a").arg(tcp.referencia));
  }
  return maquina;
}

void PanelPosicion::retraducir()
{
  setTitle(T("grupo_posicion"));
  e_base_->setText(T("coord_base"));
  mostrar(ultima_);
}

// ------------------------------------------------------------------ juntas
PanelJuntas::PanelJuntas()
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(2);

  rejilla_ = new QGridLayout();
  rejilla_->setHorizontalSpacing(6);
  rejilla_->setVerticalSpacing(1);
  col->addLayout(rejilla_);

  nota_ = new QLabel();
  nota_->setStyleSheet(QLatin1String(kGrisChico));
  nota_->setWordWrap(true);
  col->addWidget(nota_);

  retraducir();
}

PanelJuntas::Fila & PanelJuntas::fila(const QString & nombre)
{
  for (size_t i = 0; i < orden_.size(); ++i) {
    if (orden_[i] == nombre) {
      return filas_[i];
    }
  }
  // Se crean segun llegan: los nombres los pone /joint_states, no esto.
  const int i = static_cast<int>(orden_.size());
  QString corto = nombre;
  corto.replace(QLatin1String("joint_"), QLatin1String("J"));

  auto * etiqueta = new QLabel(corto);
  etiqueta->setStyleSheet(QStringLiteral("color: #666;"));
  etiqueta->setFont(mono());
  auto * valor = new QLabel();
  valor->setFont(mono(10));
  valor->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  auto * grados = new QLabel(unidades().nombre());
  grados->setStyleSheet(QStringLiteral("color: #666;"));
  grados->setFont(mono());
  auto * estado = new QLabel();
  estado->setFont(mono(8));

  rejilla_->addWidget(etiqueta, i, 0);
  rejilla_->addWidget(valor, i, 1);
  rejilla_->addWidget(grados, i, 2);
  rejilla_->addWidget(estado, i, 3);
  rejilla_->setColumnStretch(1, 1);
  rejilla_->setColumnStretch(3, 1);

  orden_.push_back(nombre);
  filas_.push_back(Fila{valor, estado, grados});
  return filas_.back();
}

void PanelJuntas::actualizar(const LecturaJuntas & juntas)
{
  ultimas_ = juntas;
  if (juntas.isEmpty()) {
    nota_->setText(T("sin_juntas"));
    for (auto & f : filas_) {
      f.valor->setText(T("sin_dato"));
      f.estado->setText(QString());
    }
    return;
  }
  nota_->setText(T("juntas_nota"));
  for (const auto & j : juntas) {
    Fila & f = fila(j.nombre);
    f.valor->setText(QStringLiteral("%1")
      .arg(unidades().mostrar(j.grados), 7, 'f', unidades().decimales()));
    f.unidad->setText(unidades().nombre());
    QString clave, color;
    encoder(j.hay_fallo, j.fallo, &clave, &color);
    f.estado->setText(T(clave));
    f.estado->setStyleSheet(QStringLiteral("color: %1;").arg(color));
  }
}

void PanelJuntas::retraducir()
{
  setTitle(T("grupo_juntas"));
  actualizar(ultimas_);
}

// ------------------------------------------------------------------- nodos
PanelNodos::PanelNodos(std::function<QString(const QString &)> ajeno)
: ajeno_(std::move(ajeno))
{
  lineas_ = new QLabel();
  lineas_->setFont(mono(8));
  lineas_->setTextFormat(Qt::RichText);
  auto * col = new QVBoxLayout(this);
  col->setSpacing(2);
  col->addWidget(lineas_);
  retraducir();
}

void PanelNodos::actualizar(const LecturaNodos & nodos)
{
  ultimos_ = nodos;
  pintar();
}

void PanelNodos::pintar()
{
  if (ultimos_.isEmpty()) {
    lineas_->setText(T("sin_dato"));
    return;
  }
  QStringList fuera;
  for (const auto & n : ultimos_) {
    QString clave, color;
    if (n.vivo) {
      estadoNodo(n.estado, &clave, &color);
    } else {
      clave = QStringLiteral("nodo_ausente");
      color = QStringLiteral("#a4161a");
    }
    QString linea = QStringLiteral("%1 <span style='color:%2'>%3</span>")
      .arg(escapar(n.nombre), color, T(clave));
    if (n.vivo && !n.detalle.isEmpty()) {
      linea += QStringLiteral(" <span style='color:#888'>%1</span>")
        .arg(escapar(ajeno_(n.detalle)));
    }
    fuera << linea;
  }
  lineas_->setText(fuera.join(QStringLiteral("<br>")));
}

void PanelNodos::retraducir()
{
  setTitle(T("grupo_nodos"));
  pintar();
}

// ------------------------------------------------------------------ enlace
namespace
{

/// Lo propio de cada puerto en la pantalla, y en ningun otro sitio.
/**
 * La aplicacion son tres modos de operacion metidos en un programa, uno por
 * puerto: simulador, USB y WiFi. Lo que cambia de uno a otro -- como se llama,
 * como lo nombra la puerta, la etiqueta de la segunda fila, que busca el boton
 * de volver a buscar, que hacer si el enlace cae, si lleva el boton de la
 * carpeta -- esta en esta tabla. El resto del panel no pregunta por que puerto
 * es: mira aqui. Ordenar la pantalla por modo, si algun dia hace falta, empieza
 * por esta tabla y no por un `if` en cada sitio.
 */
struct Lado
{
  uint8_t puerto;
  const char * palabra;   // como lo nombra la puerta: connect/rescan <palabra>
  const char * nombre;    // clave: la entrada de la primera fila
  const char * opcion;    // clave: la etiqueta de la segunda fila
  const char * buscar;    // clave: que busca el boton de volver a buscar
  const char * como;      // clave: que hacer cuando el enlace cae
  bool carpeta;           // si lleva el boton Carpeta... (D15.2)
};

const Lado kLados[] = {
  {EstadoPuerto::SIM, "sim", "puerto_sim", "opcion_mundo", "buscar_mundos",
    "enlace_como_sim", true},
  {EstadoPuerto::USB, "usb", "puerto_usb", "opcion_puerto", "buscar_puertos",
    "enlace_como_usb", false},
  {EstadoPuerto::WIFI, "wifi", "puerto_wifi", "opcion_dispositivo", "buscar_dispositivos",
    "enlace_como_wifi", false},
};

/// Cuanto se espera a que un Abrir/Cerrar tenga respuesta antes de volver a
/// encender el boton (E-24). Un rechazo de la puerta no cambia la fase, y el
/// boton no se puede quedar apagado para siempre por eso.
constexpr int kEsperaPedidoMs = 3000;

/// La fila de la tabla de ese puerto, o nada si no es ninguno.
const Lado * lado(int puerto)
{
  for (const auto & l : kLados) {
    if (l.puerto == puerto) {
      return &l;
    }
  }
  return nullptr;
}

/// La senal de un dispositivo como cuatro barras y el numero, para leerla de
/// un vistazo: cuatro barras y -47 dBm es muy buena, una barra y -85 dBm es
/// mala. Cero es "no se sabe" y no se pinta nada. Umbrales de D14.
QString senalTexto(int dbm)
{
  if (dbm == 0) {
    return QString();
  }
  const int barras = dbm >= -55 ? 4 : dbm >= -65 ? 3 : dbm >= -75 ? 2 : 1;
  static const QChar kBarra[] = {QChar(0x2582), QChar(0x2584), QChar(0x2586), QChar(0x2588)};
  QString s;
  for (int i = 0; i < 4; ++i) {
    s += i < barras ? kBarra[i] : QChar(0x2581);
  }
  return s + QStringLiteral(" %1 dBm").arg(dbm);
}

}  // namespace

QString palabraPuerto(int puerto)
{
  const Lado * l = lado(puerto);
  return l != nullptr ? QString::fromLatin1(l->palabra) : QString();
}

PanelEnlace::PanelEnlace(
  const QString & red, std::function<QString(const QString &)> ajeno)
: ajeno_(std::move(ajeno)), red_(red)
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(3);

  // Primera fila, la de bCNC: Conectar por: [modo] [Abrir]. El desplegable
  // reduce lo que se puede elegir a lo que existe; lo no disponible se ve en
  // gris y dice por que al pasar el raton.
  auto * fila = new QHBoxLayout();
  fila->setSpacing(4);
  e_puerto_ = new QLabel();
  fila->addWidget(e_puerto_);
  puerto_ = new SinRueda();
  puerto_->setFocusPolicy(Qt::StrongFocus);
  // La primera entrada es la antesala: "-- seleccionar --", sin nada elegido.
  // Abrir no se habilita hasta que el operador elige un modo de verdad.
  puerto_->addItem(QString(), static_cast<int>(EstadoPuerto::NINGUNO));
  for (const auto & l : kLados) {
    puerto_->addItem(QString(), static_cast<int>(l.puerto));
  }
  fila->addWidget(puerto_, 1);
  abrir_ = new QPushButton();
  abrir_->setMinimumWidth(72);
  // E-24: un pedido cada vez. El boton se apaga al pulsar y no vuelve hasta
  // que /link_state cambia de fase -- la respuesta de verdad -- o, si no
  // cambia porque la puerta lo rechazo, hasta pasados 3 s. Sin esto un doble
  // clic mandaba dos pedidos, y el segundo volvia como un rechazo rojo
  // ("ya se esta cerrando") justo despues de un Abrir o Cerrar que iba bien.
  pedido_ = new QTimer(this);
  pedido_->setSingleShot(true);
  connect(pedido_, &QTimer::timeout, this, [this]() {pintarPuerto();});
  connect(abrir_, &QPushButton::clicked, this, [this]() {
      if (pedido_->isActive()) {
        return;
      }
      if (puerto_estado_.fase == EstadoPuerto::SIN_PUERTO) {
        emit abrirPedido(puerto_->currentData().toInt(), opcion_->currentData().toString());
      } else {
        emit cerrarPedido();
      }
      desde_clic_.start();
      pedido_->start(kEsperaPedidoMs);
      pintarPuerto();
    });
  fila->addWidget(abrir_);
  col->addLayout(fila);

  // Segunda fila (D14): a que. La etiqueta y la lista cambian con el modo. El
  // boton de volver a buscar va AQUI y no en la primera fila: lo que se
  // vuelve a escanear es esta lista -- un cable que se acaba de enchufar, un
  // mundo recien copiado -- y los tres modos de arriba no cambian.
  auto * fila2 = new QHBoxLayout();
  fila2->setSpacing(4);
  e_opcion_ = new QLabel();
  fila2->addWidget(e_opcion_);
  opcion_ = new SinRueda();
  opcion_->setFocusPolicy(Qt::StrongFocus);
  fila2->addWidget(opcion_, 1);
  buscar_ = new QToolButton();
  buscar_->setText(QString::fromUtf8("↻"));
  buscar_->setAutoRaise(true);
  connect(buscar_, &QToolButton::clicked, this,
    [this]() {emit buscarPedido(modoEnPantalla());});
  fila2->addWidget(buscar_);
  // Solo en el simulador: la carpeta de donde salen los mundos, para copiar
  // uno nuevo y pulsar el boton de volver a buscar.
  mundos_ = new QToolButton();
  mundos_->setAutoRaise(true);
  connect(mundos_, &QToolButton::clicked, this, &PanelEnlace::mundosPedido);
  fila2->addWidget(mundos_);
  col->addLayout(fila2);

  ayuda_ = new QLabel();
  ayuda_->setWordWrap(true);
  ayuda_->setStyleSheet(QLatin1String(kGrisChico));
  ayuda_->setVisible(false);
  col->addWidget(ayuda_);

  connect(puerto_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {pintarOpciones(); pintarPuerto();});
  connect(opcion_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {
      const int m = EstadoPuerto::indice(modoEnPantalla());
      if (opcion_->isEnabled() && m >= 0) {
        elegida_[m] = opcion_->currentData().toString();
      }
      pintarPuerto();
    });

  enlace_ = new QLabel();
  col->addWidget(enlace_);

  // El paso en curso, tal como lo redacta link_manager, y una barra ocupada
  // mientras algo esta en marcha: el progreso de conectar va aqui, en linea,
  // y no en un dialogo (D15).
  detalle_ = new QLabel();
  detalle_->setWordWrap(true);
  detalle_->setStyleSheet(QLatin1String(kGrisChico));
  detalle_->setVisible(false);
  col->addWidget(detalle_);

  progreso_ = new QProgressBar();
  progreso_->setRange(0, 0);
  progreso_->setTextVisible(false);
  progreso_->setFixedHeight(6);
  progreso_->setVisible(false);
  col->addWidget(progreso_);

  boton_ = new QLabel();
  boton_->setStyleSheet(QLatin1String(kRojo));
  boton_->setVisible(false);
  col->addWidget(boton_);

  marco_ = new QLabel();
  marco_->setStyleSheet(QStringLiteral("color: #666;"));
  col->addWidget(marco_);

  edad_ = new QLabel();
  edad_->setStyleSheet(QLatin1String(kGrisChico));
  col->addWidget(edad_);

  como_ = new QLabel();
  como_->setWordWrap(true);
  como_->setStyleSheet(QStringLiteral(
      "background: #fff3cd; color: #5c4400; border: 1px solid #d9a520;"
      " border-radius: 3px; padding: 4px;"));
  como_->setVisible(false);
  col->addWidget(como_);

  retraducir();
}

QString PanelEnlace::nombrePuerto(uint8_t puerto) const
{
  const Lado * l = lado(puerto);
  return l != nullptr ? T(l->nombre) : QString();
}

uint8_t PanelEnlace::modoEnPantalla() const
{
  // Con puerto puesto, el publicado; sin el, el que el operador tiene elegido.
  if (hay_puerto_ && puerto_estado_.puerto != EstadoPuerto::NINGUNO) {
    return puerto_estado_.puerto;
  }
  return static_cast<uint8_t>(puerto_->currentData().toInt());
}

void PanelEnlace::actualizar(const Estado & estado)
{
  ultimo_ = estado;
  hay_estado_ = true;
  // Se esconde, no se vacia: una etiqueta vacia sigue ocupando su linea y deja
  // un hueco que parece que falta algo. Y solo cuando esta pulsado: una linea
  // que dice "no pulsado" a todas horas es una linea que se deja de leer.
  boton_->setText(T("paro_fisico"));
  boton_->setVisible(estado.estop_hw);
  marco_->setText(T("marco_activo").arg(QString::fromStdString(estado.active_frame)));
  // Cerrar depende tambien de si hay movimiento, que llega por aqui.
  pintarPuerto();
  pintarEnlace();
}

void PanelEnlace::actualizarPuerto(const EstadoPuerto & puerto)
{
  // La fase cambio: el pedido en vuelo tuvo respuesta y el boton vuelve a
  // pintarse por lo publicado (E-24). Una republicacion en la misma fase --
  // un rescan, otro detalle -- no cuenta como respuesta. Pero no antes de un
  // doble clic desde el primero: link_manager pasa a CONNECTING en unos
  // 100 ms, y el segundo clic de un doble clic caeria sobre el Cerrar recien
  // encendido y cancelaria la conexion que el primero acaba de pedir.
  if (pedido_->isActive() && (!hay_puerto_ || puerto.fase != puerto_estado_.fase)) {
    const qint64 queda = QApplication::doubleClickInterval() - desde_clic_.elapsed();
    if (queda > 0) {
      pedido_->start(static_cast<int>(queda));
    } else {
      pedido_->stop();
    }
  }
  puerto_estado_ = puerto;
  hay_puerto_ = true;
  // Al cerrar un puerto, la primera fila vuelve a la antesala: la eleccion
  // siguiente es del operador, no un resto de la anterior.
  if (puerto.puerto != EstadoPuerto::NINGUNO) {
    tuvo_puerto_ = true;
  } else if (puerto.fase == EstadoPuerto::SIN_PUERTO && tuvo_puerto_) {
    tuvo_puerto_ = false;
    const bool antes = puerto_->blockSignals(true);
    puerto_->setCurrentIndex(0);
    puerto_->blockSignals(antes);
  }
  pintarPuerto();
  pintarOpciones();
  pintarPuerto();
  pintarEnlace();
}

void PanelEnlace::pintarPuerto()
{
  using P = EstadoPuerto;
  auto * modelo = qobject_cast<QStandardItemModel *>(puerto_->model());
  for (int i = 0; i < puerto_->count(); ++i) {
    const auto p = static_cast<uint8_t>(puerto_->itemData(i).toInt());
    const int k = P::indice(p);
    if (k < 0) {
      puerto_->setItemText(i, T("puerto_seleccionar"));
      continue;
    }
    puerto_->setItemText(i, nombrePuerto(p));
    const bool disponible = hay_puerto_ && puerto_estado_.disponible[k];
    if (modelo != nullptr) {
      auto * item = modelo->item(i);
      if (item != nullptr) {
        item->setEnabled(disponible);
        item->setToolTip(disponible ? QString()
          : T("puerto_no_disponible").arg(ajeno_(puerto_estado_.motivo[k])));
      }
    }
  }
  // Con puerto puesto, el desplegable ensena EL PUBLICADO, no el pulsado.
  if (puerto_estado_.puerto != P::NINGUNO) {
    const int i = puerto_->findData(static_cast<int>(puerto_estado_.puerto));
    if (i >= 0 && puerto_->currentIndex() != i) {
      const bool antes = puerto_->blockSignals(true);
      puerto_->setCurrentIndex(i);
      puerto_->blockSignals(antes);
    }
  }
  const bool sin_puerto = hay_puerto_ && puerto_estado_.fase == P::SIN_PUERTO;
  puerto_->setEnabled(sin_puerto);
  opcion_->setEnabled(sin_puerto);
  // Volver a buscar solo tiene sentido con un modo elegido y sin puerto
  // puesto; fuera de eso se apaga.
  buscar_->setEnabled(sin_puerto && P::indice(modoEnPantalla()) >= 0);
  mundos_->setEnabled(sin_puerto);
  // Cada ramal pone su texto, su tooltip y si se puede pulsar (E-25). Antes
  // el tooltip solo se ponia en dos, y el ultimo puesto se quedaba: la ayuda
  // de Cerrar aparecia sobre "Cerrando...", y un Cerrar apagado por un
  // movimiento no decia por que.
  const bool en_vuelo = pedido_->isActive();
  if (!hay_puerto_) {
    abrir_->setText(T("puerto_abrir"));
    abrir_->setToolTip(T("puerto_sin_sistema_ayuda"));
    abrir_->setEnabled(false);
  } else if (sin_puerto) {
    abrir_->setText(T("puerto_abrir"));
    const int k = P::indice(static_cast<uint8_t>(puerto_->currentData().toInt()));
    // Abrir solo con un modo elegido y disponible y, si se eligio una opcion,
    // con esa opcion disponible. Sin opcion elegida siempre vale: la de por
    // defecto la resuelve link_manager.
    bool vale = (k >= 0) && puerto_estado_.disponible[k];
    const QString op = opcion_->currentData().toString();
    if (vale && !op.isEmpty()) {
      vale = false;
      for (const auto & o : puerto_estado_.opciones[k]) {
        if (o.valor == op) {
          vale = o.disponible;
        }
      }
    }
    if (en_vuelo) {
      abrir_->setToolTip(T("puerto_pedido_ayuda"));
    } else {
      abrir_->setToolTip(vale ? T("puerto_abrir_ayuda") : T("puerto_abrir_elige"));
    }
    abrir_->setEnabled(vale && !en_vuelo);
  } else if (puerto_estado_.fase == P::CERRANDO) {
    abrir_->setText(T("puerto_cerrando"));
    abrir_->setToolTip(T("puerto_cerrando_ayuda"));
    abrir_->setEnabled(false);
  } else {
    abrir_->setText(T("puerto_cerrar"));
    // Conectado y con algo moviendose, link_manager rechaza disconnect ("para
    // primero"): cerrar no es parar. El boton lo dice apagandose, con lo que
    // publica /system_state, en vez de dejar pulsar para leer un rechazo, y
    // el tooltip dice que hacer. Perdido o fallido se cierra siempre: no hay
    // nada que ROS vea moverse.
    const bool moviendo = puerto_estado_.fase == P::CONECTADO && hay_estado_ &&
      ultimo_.motion_active;
    if (en_vuelo) {
      abrir_->setToolTip(T("puerto_pedido_ayuda"));
    } else if (moviendo) {
      abrir_->setToolTip(T("puerto_cerrar_moviendo"));
    } else if (puerto_estado_.fase == P::CONECTANDO) {
      abrir_->setToolTip(T("puerto_cerrar_conectando_ayuda"));
    } else {
      abrir_->setToolTip(T("puerto_cerrar_ayuda"));
    }
    abrir_->setEnabled(!moviendo && !en_vuelo);
  }
}

void PanelEnlace::pintarOpciones()
{
  using P = EstadoPuerto;
  const uint8_t m = modoEnPantalla();
  const int k = P::indice(m);
  const Lado * l = lado(m);
  // Sin modo elegido no hay segunda fila que ensenar: la antesala es una
  // fila sola, y lo demas aparece cuando el operador ha dicho por donde.
  const bool hay_modo = (l != nullptr);
  e_opcion_->setVisible(hay_modo);
  opcion_->setVisible(hay_modo);
  buscar_->setVisible(hay_modo);
  mundos_->setVisible(hay_modo && l->carpeta);
  if (!hay_modo) {
    ayuda_->setVisible(false);
    return;
  }
  e_opcion_->setText(T(l->opcion));
  buscar_->setToolTip(T(l->buscar));

  // La lista se rehace entera desde lo publicado. Se bloquean las senales
  // para que rellenarla no cuente como una eleccion del operador. La primera
  // entrada es la antesala; que valor toma si se deja asi lo dice la linea
  // de ayuda, no la entrada.
  const bool antes = opcion_->blockSignals(true);
  opcion_->clear();
  opcion_->addItem(T("puerto_seleccionar"), QString());
  if (hay_puerto_) {
    for (const auto & o : puerto_estado_.opciones[k]) {
      const QString senal = senalTexto(o.senal_dbm);
      opcion_->addItem(
        senal.isEmpty() ? o.texto : o.texto + QStringLiteral("   ") + senal, o.valor);
    }
  }
  // Con puerto puesto se ensena la opcion con la que se abrio; sin el, lo
  // ultimo que el operador eligio para ese modo, si sigue existiendo. La de
  // con puerto llega ya resuelta (E-28): abierto con la de por defecto, es
  // "arm_world.sdf" y no "-- seleccionar --", que parecia que no habia nada.
  QString mostrar;
  if (hay_puerto_ && puerto_estado_.puerto != P::NINGUNO) {
    mostrar = puerto_estado_.opcion_activa;
  } else {
    mostrar = elegida_[k];
  }
  int i = mostrar.isEmpty() ? 0 : opcion_->findData(mostrar);
  if (i < 0 && hay_puerto_ && puerto_estado_.puerto != P::NINGUNO) {
    // Con el puerto puesto se ensena con que se abrio aunque ya no este en
    // la lista: "(el primero que conteste)" en WiFi sin nadie a la vista.
    opcion_->addItem(mostrar, mostrar);
    i = opcion_->count() - 1;
  }
  opcion_->setCurrentIndex(i >= 0 ? i : 0);
  opcion_->blockSignals(antes);
  pintarAyuda();
}

void PanelEnlace::pintarAyuda()
{
  using P = EstadoPuerto;
  const uint8_t m = modoEnPantalla();
  const int k = P::indice(m);
  if (lado(m) == nullptr || k < 0) {
    ayuda_->setVisible(false);
    return;
  }
  // The items stay as pintarOpciones built them; only their state and the
  // translated reason are set here. Entry 0 is the "-- choose --" row, and
  // an entry past the published list is the option the port was opened with.
  auto * modelo = qobject_cast<QStandardItemModel *>(opcion_->model());
  const int publicadas = hay_puerto_ ? static_cast<int>(puerto_estado_.opciones[k].size()) : 0;
  if (modelo != nullptr) {
    for (int i = 1; i < opcion_->count() && i <= publicadas; ++i) {
      const auto & o = puerto_estado_.opciones[k][i - 1];
      auto * item = modelo->item(i);
      if (item != nullptr) {
        item->setEnabled(o.disponible);
        item->setToolTip(o.disponible ? QString()
          : T("puerto_no_disponible").arg(ajeno_(o.motivo)));
      }
    }
  }

  const QString por_defecto = hay_puerto_ ? puerto_estado_.por_defecto[k] : QString();
  const bool sin_puerto = hay_puerto_ && puerto_estado_.fase == P::SIN_PUERTO;
  QString ayuda = hay_puerto_ ? ajeno_(puerto_estado_.ayuda[k]) : QString();
  if (!por_defecto.isEmpty() && !ayuda.contains(por_defecto)) {
    ayuda = (ayuda.isEmpty() ? QString() : ayuda + QLatin1Char(' '))
      + T("opcion_sin_elegir").arg(por_defecto);
  }
  ayuda_->setText(ayuda);
  ayuda_->setVisible(sin_puerto && !ayuda.isEmpty());
}

void PanelEnlace::pintarEnlace()
{
  using P = EstadoPuerto;
  const QString nombre = nombrePuerto(puerto_estado_.puerto);
  QString texto;
  const char * estilo = kGris;
  bool ocupado = false;
  bool ayuda = false;
  if (!hay_puerto_) {
    // Sin /link_state no se sabe nada del puerto: nadie lo publica, y eso
    // es que falta el sistema, no que falte el brazo.
    texto = T("sin_sistema");
    estilo = "color: #6c757d;";
  } else {
    switch (puerto_estado_.fase) {
      case P::SIN_PUERTO:
        texto = T("enlace_sin_puerto");
        estilo = kGris;
        break;
      case P::CONECTANDO:
        texto = T("enlace_conectando").arg(nombre);
        estilo = kAmbar;
        ocupado = true;
        break;
      case P::CONECTADO:
        if (!hay_estado_) {
          // Puerto abierto y /system_state cortado (E-16): lo que falta es el
          // sistema -- mode_manager reiniciandose --, no el brazo. Decir "sin
          // enlace" y mandar a revisar Gazebo seria mandar a por algo que no
          // se ha ido.
          texto = T("sin_sistema");
          estilo = "color: #6c757d;";
        } else if (ultimo_.link_ok) {
          texto = T("enlace_ok");
          estilo = kVerde;
        } else {
          texto = T("enlace_no");
          estilo = kRojo;
          ayuda = true;
        }
        break;
      case P::ENLACE_PERDIDO:
        texto = T("enlace_perdido").arg(nombre);
        estilo = kRojo;
        ocupado = true;
        ayuda = true;
        break;
      case P::CERRANDO:
        texto = T("enlace_cerrando");
        estilo = kGris;
        ocupado = true;
        break;
      case P::FALLIDO:
        texto = T("enlace_fallido").arg(nombre);
        estilo = kRojo;
        ayuda = true;
        break;
      default:
        break;
    }
  }
  enlace_->setText(texto);
  enlace_->setStyleSheet(QLatin1String(estilo));

  QString detalle = ajeno_(puerto_estado_.detalle);
  if (puerto_estado_.fase == P::ENLACE_PERDIDO && puerto_estado_.intento > 0) {
    detalle = T("enlace_intento")
      .arg(static_cast<int>(puerto_estado_.intento))
      .arg(static_cast<int>(puerto_estado_.max_intentos))
      + QStringLiteral(" · ") + detalle;
  }
  detalle_->setText(detalle);
  detalle_->setVisible(hay_puerto_ && !detalle.isEmpty());
  progreso_->setVisible(ocupado);
  // Solo cuando falta: unas instrucciones de conexion permanentes son ruido el
  // 99 % del tiempo y dejan de leerse para el 1 % que importa.
  como_->setText(comoConectar());
  como_->setVisible(hay_puerto_ && ayuda && !como_->text().isEmpty());
}

void PanelEnlace::desconectado()
{
  // Sin /system_state no se sabe nada del brazo. Del puerto si: /link_state
  // es de link_manager, no de mode_manager, y sigue valiendo. Borrar aqui
  // hay_puerto_ dejaba el panel en SIN SISTEMA con Abrir y Cerrar apagados
  // tras reiniciar la capa (E-16): link_manager no republica un CONNECTED
  // estable, y nada volvia a ponerlo a verdadero.
  hay_estado_ = false;
  retraducir();
}

void PanelEnlace::edad(double segundos)
{
  // Mientras el sistema publica, esto vale siempre lo mismo -- el periodo -- y
  // una linea que dice lo mismo a todas horas se deja de leer. Aparece cuando
  // empieza a significar algo.
  if (segundos < 1.5) {
    edad_->setVisible(false);
    return;
  }
  edad_->setText(T("enlace_desde").arg(QStringLiteral("%1 s").arg(segundos, 0, 'f', 0)));
  edad_->setVisible(true);
}

QString PanelEnlace::comoConectar() const
{
  if (puerto_estado_.fase == EstadoPuerto::FALLIDO) {
    return T("enlace_como_fallido").arg(nombrePuerto(puerto_estado_.puerto));
  }
  const Lado * l = lado(puerto_estado_.puerto);
  if (l == nullptr) {
    return QString();
  }
  // Solo el de WiFi lleva hueco: la red en la que tiene que estar este equipo.
  const QString texto = T(l->como);
  return texto.contains(QLatin1String("%1")) ? texto.arg(red_) : texto;
}

void PanelEnlace::repintarAjeno()
{
  pintarPuerto();
  pintarAyuda();
  pintarEnlace();
}

void PanelEnlace::retraducir()
{
  setTitle(T("grupo_enlace"));
  e_puerto_->setText(T("puerto_conectar_por"));
  mundos_->setText(T("mundos_boton"));
  mundos_->setToolTip(T("mundos_ayuda"));
  pintarPuerto();
  pintarOpciones();
  pintarPuerto();
  if (hay_estado_) {
    actualizar(ultimo_);
    return;
  }
  boton_->setVisible(false);
  marco_->setText(QString());
  edad_->setVisible(false);
  pintarEnlace();
}

// ----------------------------------------------------------------- alarmas
PanelAlarmas::PanelAlarmas()
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(2);

  cuenta_ = new Pulsable();
  cuenta_->setAlignment(Qt::AlignCenter);
  cuenta_->setMinimumHeight(30);
  cuenta_->setCursor(Qt::PointingHandCursor);
  connect(cuenta_, &Pulsable::pulsada, this, &PanelAlarmas::pulsada);
  QFont f;
  f.setBold(true);
  cuenta_->setFont(f);
  col->addWidget(cuenta_);

  pista_ = new QLabel();
  pista_->setStyleSheet(QLatin1String(kGrisChico));
  pista_->setAlignment(Qt::AlignCenter);
  col->addWidget(pista_);

  retraducir();
}

void PanelAlarmas::actualizar(const std::vector<Alarma> & alarmas)
{
  alarmas_ = alarmas;
  pintar();
}

void PanelAlarmas::pintar()
{
  if (alarmas_.empty()) {
    cuenta_->setText(T("alarmas_ninguna"));
    cuenta_->setStyleSheet(QLatin1String(kGris));
    pista_->setText(QString());
    return;
  }
  // El color lo manda la PEOR: una lista con un aviso y un bloqueo no es
  // amarilla, porque hay algo que esta impidiendo mover el brazo.
  bool hay_corte = false;
  bool todo_aviso = true;
  for (const auto & a : alarmas_) {
    if (a.severity == Estado::SEVERITY_DEENERGISE) {
      hay_corte = true;
    }
    if (a.severity != Estado::SEVERITY_NOTICE) {
      todo_aviso = false;
    }
  }
  const QString fondo = hay_corte ? QStringLiteral("#6a040f")
    : (todo_aviso ? QStringLiteral("#d9a520") : QStringLiteral("#a4161a"));
  const QString letra = todo_aviso && !hay_corte
    ? QStringLiteral("#000000") : QStringLiteral("#ffffff");

  cuenta_->setText(T("alarmas_hay").arg(static_cast<int>(alarmas_.size())));
  cuenta_->setStyleSheet(
    QStringLiteral("background: %1; color: %2; border-radius: 3px;")
    .arg(fondo, letra));
  pista_->setText(T("alarmas_ver"));
}

void PanelAlarmas::retraducir()
{
  setTitle(T("grupo_alarmas"));
  pintar();
}

// ---------------------------------------------------------------- la burbuja
DialogoAlarmas::DialogoAlarmas(QWidget * padre, Puente * puente, bool hay_reinicio)
: QDialog(padre), puente_(puente)
{
  setWindowFlags(Qt::Tool | Qt::WindowTitleHint | Qt::WindowCloseButtonHint);
  setModal(false);
  resize(420, 320);

  auto * col = new QVBoxLayout(this);

  auto * scroll = new QScrollArea();
  scroll->setWidgetResizable(true);
  cuerpo_ = new QLabel();
  cuerpo_->setWordWrap(true);
  cuerpo_->setTextFormat(Qt::RichText);
  cuerpo_->setAlignment(Qt::AlignTop);
  cuerpo_->setMargin(6);
  scroll->setWidget(cuerpo_);
  col->addWidget(scroll, 1);

  auto * fila = new QHBoxLayout();
  borrar_ = new QPushButton();
  connect(borrar_, &QPushButton::clicked, this, &DialogoAlarmas::borrarPedido);
  fila->addWidget(borrar_);

  reiniciar_ = new QPushButton();
  connect(reiniciar_, &QPushButton::clicked, this, &DialogoAlarmas::reinicioPedido);
  // Sin orden de reinicio configurada no se ofrece: una instalacion que no ha
  // dicho como se reinicia no debe ser adivinada.
  reiniciar_->setVisible(hay_reinicio);
  fila->addWidget(reiniciar_);

  fila->addStretch(1);
  cerrar_ = new QPushButton();
  connect(cerrar_, &QPushButton::clicked, this, &QDialog::hide);
  fila->addWidget(cerrar_);
  col->addLayout(fila);

  retraducir();
}

void DialogoAlarmas::mostrar(const std::vector<Alarma> & alarmas)
{
  alarmas_ = alarmas;
  pintar();
}

void DialogoAlarmas::pintar()
{
  if (alarmas_.empty()) {
    cuerpo_->setText(QStringLiteral("<i>%1</i>").arg(T("alarmas_ninguna")));
    return;
  }
  QStringList trozos;
  for (const auto & a : alarmas_) {
    QString clave_sev, color;
    severidad(a.severity, &clave_sev, &color);
    QStringList bloque;
    bloque << QStringLiteral("<b>%1</b> &mdash; %2 <span style='color:%3'>[%4]</span>")
      .arg(T("alarma_cabecera").arg(static_cast<int>(a.cause)), T(claveAlarma(a.cause)),
      color, T(clave_sev));
    // El detalle y la accion los redacta quien levanto la alarma; se traducen
    // por el traductor del sistema, no por la tabla de textos.
    if (!a.detail.empty()) {
      bloque << escapar(puente_->texto(QString::fromStdString(a.detail)));
    }
    if (!a.action.empty()) {
      bloque << QStringLiteral("<i>%1</i>")
        .arg(escapar(puente_->texto(QString::fromStdString(a.action))));
    }
    trozos << bloque.join(QStringLiteral("<br>"));
  }
  cuerpo_->setText(trozos.join(QStringLiteral("<hr>")));
}

void DialogoAlarmas::retraducir()
{
  setWindowTitle(T("dialogo_alarmas"));
  borrar_->setText(T("alarma_borrar"));
  reiniciar_->setText(T("alarma_reiniciar"));
  cerrar_->setText(T("boton_cerrar"));
  pintar();
}

}  // namespace barc_gui
