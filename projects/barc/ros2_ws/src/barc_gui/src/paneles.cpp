#include "barc_gui/ventana.hpp"

#include <map>

#include <QActionGroup>
#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QFont>
#include <QFontMetrics>
#include <QGridLayout>
#include <QScrollBar>
#include <QHBoxLayout>
#include <QIcon>
#include <QKeyEvent>
#include <QMenuBar>
#include <QMessageBox>
#include <QProcess>
#include <QScrollArea>
#include <QSplitter>
#include <QStatusBar>
#include <QVBoxLayout>
#include <QWheelEvent>

namespace barc_gui
{

namespace
{

constexpr int kAnchoColumna = 340;
constexpr int kAltoIconoMenu = 18;
// El registro se mide en LINEAS, no en pixeles: ocho lineas siguen siendo ocho
// en otra pantalla o con otro DPI.
constexpr int kLineasRegistro = 8;
// Suficiente para seguir lo que paso, poco para que el widget siga rapido: seis
// nodos publican ahi y algunos repiten mientras dura una condicion.
constexpr std::size_t kMaxLineas = 500;
constexpr int kMaxHistorial = 100;

// El modo y su color. El texto sale del traductor; el color no es idioma.
const std::map<uint8_t, std::pair<const char *, const char *>> & modos()
{
  using E = barc_interfaces::msg::SystemState;
  static const std::map<uint8_t, std::pair<const char *, const char *>> M = {
    {E::MODE_IDLE, {"modo_idle", "#2d6a4f"}},
    {E::MODE_JOG, {"modo_jog", "#1d4e89"}},
    // OCRE mientras se mueve: dice "cuidado" sin llegar al amarillo, que
    // obligaria a pasar el texto a negro. El banner se lee mejor si el peso
    // del texto es el mismo pase lo que pase.
    {E::MODE_MOVE, {"modo_move", "#a06000"}},
    // Y AZUL al llegar, un par de segundos. No es adorno: durante ese rato el
    // sistema no autoriza nada, asi que el cartel dice algo cierto sobre lo que
    // se puede hacer, no solo sobre lo que paso.
    {E::MODE_ARRIVED, {"modo_arrived", "#1d4e89"}},
    // Rojo, y no es una alarma. El rojo dice que lo pedido NO se pudo cumplir,
    // no que algo se haya roto: el brazo esta bien, no se bloquea nada y las
    // alarmas siguen en su propio apartado. Es la unica forma de que un aviso
    // llegue a quien mira el brazo y no la pantalla.
    {E::MODE_UNREACHABLE, {"modo_inalcanzable", "#b02a37"}},
    {E::MODE_AUTO, {"modo_auto", "#1d4e89"}},
    {E::MODE_TEACH, {"modo_teach", "#9c6f19"}},
    {E::MODE_ESTOP, {"modo_estop", "#a4161a"}},
    {E::MODE_ALARM, {"modo_alarm", "#a4161a"}},
    // Sin puerto es gris neutro: nadie ha elegido, no falta nada. Desconectado
    // lleva un indigo propio, elegido en pantalla (D15): no es una alarma ni
    // un paro, es un puerto elegido que no contesta.
    {E::MODE_NO_PORT, {"modo_sin_puerto", "#6c757d"}},
    {E::MODE_DISCONNECTED, {"modo_desconectado", "#5c4b8a"}},
  };
  return M;
}

// La causa de la alarma, en corto, para el banner (E-26). Es otra tabla que la
// de la burbuja de alarmas (claveAlarma, en paneles_estado.cpp) a proposito: la
// franja es estrecha y en el menu de movimiento va sola, asi que aqui cabe
// "encoder sin lectura" y no "desfase de encoder en la junta tal". Lo largo
// sigue en la burbuja y el detalle en la linea de debajo del banner.
//
// Una causa que no este aqui (un valor nuevo de SystemState.msg que esta
// ventana aun no conoce) NO se inventa un nombre: cae al texto con numero.
const std::map<uint8_t, const char *> & causas()
{
  using E = barc_interfaces::msg::SystemState;
  static const std::map<uint8_t, const char *> C = {
    {E::ALARM_TILT, "causa_tilt"},
    {E::ALARM_JOINT_LIMIT, "causa_limite"},
    {E::ALARM_ENCODER_MISMATCH, "causa_encoder"},
    {E::ALARM_HOMING_FAILED, "causa_homing"},
    {E::ALARM_ROUTE_INVALID, "causa_ruta"},
    {E::ALARM_OTHER, "causa_otra"},
    {E::ALARM_ENCODER_LOST, "causa_enc_perdido"},
    {E::ALARM_ENCODER_BUS, "causa_enc_bus"},
    {E::ALARM_DRIVER_FAULT, "causa_driver"},
  };
  return C;
}

const std::map<int, std::pair<const char *, const char *>> & niveles()
{
  static const std::map<int, std::pair<const char *, const char *>> N = {
    {0, {"niv_info", "#444444"}},
    {1, {"niv_aviso", "#a06000"}},
    {2, {"niv_error", "#a4161a"}},
  };
  return N;
}

}  // namespace

QFont mono(int punto)
{
  QFont f(QStringLiteral("monospace"), punto);
  f.setStyleHint(QFont::TypeWriter);
  return f;
}

// ---------------------------------------------------------------- Pulsable
void Pulsable::mousePressEvent(QMouseEvent * evento)
{
  emit pulsada();
  QLabel::mousePressEvent(evento);
}

// ---------------------------------------------------------------- SinRueda
void SinRueda::wheelEvent(QWheelEvent * evento)
{
  evento->ignore();
}

// ------------------------------------------------------------ LineaComando
LineaComando::LineaComando()
{
  setFont(mono());
}

void LineaComando::keyPressEvent(QKeyEvent * evento)
{
  if (evento->key() == Qt::Key_Up && !historial_.isEmpty()) {
    indice_ = (indice_ < 0) ? historial_.size() - 1 : qMax(0, indice_ - 1);
    setText(historial_.at(indice_));
    return;
  }
  if (evento->key() == Qt::Key_Down && !historial_.isEmpty()) {
    if (indice_ < 0) {
      return;
    }
    ++indice_;
    if (indice_ >= historial_.size()) {
      indice_ = -1;
      clear();
    } else {
      setText(historial_.at(indice_));
    }
    return;
  }
  indice_ = -1;
  QLineEdit::keyPressEvent(evento);
}

// --------------------------------------------------------------- PanelModo
PanelModo::PanelModo(std::function<QString(const QString &)> ajeno, bool compacto)
: ajeno_(std::move(ajeno)), compacto_(compacto)
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(4);

  banner_ = new Pulsable();
  banner_->setAlignment(Qt::AlignCenter);
  QFont f;
  f.setPointSize(11);
  f.setBold(true);
  banner_->setFont(f);
  banner_->setMinimumHeight(32);
  col->addWidget(banner_);

  detalle_ = new QLabel();
  detalle_->setWordWrap(true);
  col->addWidget(detalle_);

  permisos_ = new QLabel();
  permisos_->setStyleSheet(QStringLiteral("color: #666;"));
  permisos_->setWordWrap(true);
  col->addWidget(permisos_);

  if (compacto_) {
    // Solo la franja. Se esconden en vez de no crearse para que el resto del
    // panel no tenga que preguntar si existen antes de escribir en ellos.
    detalle_->hide();
    permisos_->hide();
    setTitle(QString());
    setFlat(true);
    col->setContentsMargins(0, 0, 0, 0);
  }

  retraducir();
}

void PanelModo::pintar(const QString & texto, const QString & color)
{
  // Texto SIEMPRE blanco. Los colores del banner se eligen oscuros a
  // proposito para que asi sea: uno que obligase a pasar a negro cambiaria el
  // peso del cartel al cambiar de estado, y el cartel tiene que verse igual de
  // fuerte diga lo que diga.
  banner_->setText(texto);
  banner_->setStyleSheet(
    QStringLiteral("background: %1; color: white; border-radius: 3px;").arg(color));
}

void PanelModo::desconectado()
{
  hay_estado_ = false;
  retraducir();
}

void PanelModo::actualizar(const Puente::Estado & estado)
{
  using E = barc_interfaces::msg::SystemState;
  ultimo_ = estado;
  hay_estado_ = true;

  QString nombre;
  QString color = QStringLiteral("#6c757d");
  auto it = modos().find(estado.mode);
  if (it != modos().end()) {
    nombre = T(it->second.first);
    color = QString::fromLatin1(it->second.second);
  } else {
    nombre = T("modo_desconocido").arg(estado.mode);
  }
  // El tooltip solo dice algo en ALARMA; fuera se vacia para que no se quede el
  // numero de una alarma que ya se borro.
  QString ayuda;
  if (estado.mode == E::MODE_ALARM) {
    // En ALARMA la pregunta deja de ser "que hace" y pasa a ser "cual". Se
    // dice por su nombre; el numero va al tooltip, que es donde lo busca quien
    // lo necesita, y no al cartel, que es donde lo lee quien tiene prisa.
    auto c = causas().find(estado.alarm_cause);
    if (c != causas().end()) {
      nombre = T("modo_alarm_causa").arg(T(c->second));
    } else {
      nombre = T("modo_alarm_codigo").arg(estado.alarm_cause);
    }
    ayuda = T("modo_alarm_ayuda").arg(static_cast<int>(estado.alarm_cause));
  }
  banner_->setToolTip(ayuda);
  // TEACH sobrevive a un jog: el estado dice JOG y la sesion sigue abierta, asi
  // que se muestran los dos en vez de esconder uno.
  if (estado.base_mode == E::MODE_TEACH && estado.mode != E::MODE_TEACH) {
    nombre = QStringLiteral("%1  ·  %2").arg(nombre, T("ensenando_sufijo"));
  }
  pintar(nombre, color);

  // status_message lo redacta mode_manager, en su idioma. Lo traduce el
  // traductor del sistema, no la tabla de textos: esa solo sabe de lo que
  // escribe esta ventana.
  detalle_->setText(ajeno_(QString::fromStdString(estado.status_message)));

  QStringList permitido;
  if (estado.allow_jog) {permitido << T("perm_jog");}
  if (estado.allow_goal) {permitido << T("perm_metas");}
  if (estado.allow_route) {permitido << T("perm_rutas");}
  permisos_->setText(
    T("permitido").arg(permitido.isEmpty() ? T("permitido_nada") : permitido.join(", ")));
}

void PanelModo::retraducir()
{
  // En compacto no hay titulo que poner: la franja se explica sola por el
  // color y la palabra que lleva dentro.
  if (!compacto_) {
    setTitle(T("grupo_modo"));
  }
  if (hay_estado_) {
    actualizar(ultimo_);
    return;
  }
  pintar(T("sin_sistema"), QStringLiteral("#6c757d"));
  banner_->setToolTip(QString());
  detalle_->setText(T("sin_sistema_det"));
  permisos_->setText(T("permitido").arg(T("permitido_scd")));
}

// ----------------------------------------------------------- PanelRegistro
PanelRegistro::PanelRegistro(std::function<QString(const QString &)> ajeno)
: ajeno_(std::move(ajeno))
{
  auto * col = new QVBoxLayout(this);
  col->setContentsMargins(0, 0, 0, 0);
  col->setSpacing(2);

  vista_ = new QTextEdit();
  vista_->setReadOnly(true);
  // Ajusta en vez de desplazar en horizontal: en una columna estrecha, un
  // registro que hay que arrastrar de lado no se lee.
  vista_->setLineWrapMode(QTextEdit::WidgetWidth);
  const QFont f = mono(8);
  vista_->setFont(f);
  const int marco = 2 * (vista_->frameWidth() +
    static_cast<int>(vista_->document()->documentMargin()));
  vista_->setFixedHeight(QFontMetrics(f).lineSpacing() * kLineasRegistro + marco);
  col->addWidget(vista_);
}

void PanelRegistro::anadir(const Puente::Evento & evento)
{
  Linea l;
  l.nivel = evento.level;
  l.fuente = QString::fromStdString(evento.source);
  l.texto = QString::fromStdString(evento.text);
  lineas_.push_back(l);
  if (lineas_.size() > kMaxLineas) {
    lineas_.erase(lineas_.begin(), lineas_.begin() + (lineas_.size() - kMaxLineas));
  }
  escribir(l);
}

void PanelRegistro::anadirPropia(int nivel, const QString & clave,
  const QString & a1, const QString & a2)
{
  Linea l;
  l.nivel = nivel;
  l.fuente = QStringLiteral("gui");
  l.clave = clave;
  l.a1 = a1;
  l.a2 = a2;
  lineas_.push_back(l);
  if (lineas_.size() > kMaxLineas) {
    lineas_.erase(lineas_.begin(), lineas_.begin() + (lineas_.size() - kMaxLineas));
  }
  escribir(l);
}

void PanelRegistro::escribir(const Linea & linea)
{
  auto it = niveles().find(linea.nivel);
  const char * clave_nivel = (it != niveles().end()) ? it->second.first : "niv_info";
  const char * color = (it != niveles().end()) ? it->second.second : "#444444";

  QString cuerpo = ajeno_(linea.texto);
  if (!linea.clave.isEmpty()) {
    cuerpo = T(linea.clave.toStdString());
    if (!linea.a1.isNull()) {cuerpo = cuerpo.arg(linea.a1);}
    if (!linea.a2.isNull()) {
      // A rejection carries input_router's reason, written in English by that
      // node; the action name in a1 is machine vocabulary and stays as it is.
      const bool ajena = linea.clave == QLatin1String("log_rechazo");
      cuerpo = cuerpo.arg(ajena ? ajeno_(linea.a2) : linea.a2);
    }
  }

  // El nivel solo se escribe en avisos y errores: la informativa es el caso
  // comun y etiquetarla gasta un ancho que en esta columna no sobra; pero
  // dejar la distincion SOLO en el color la pierde de reojo.
  const QString marca = (linea.nivel == 0)
    ? QString()
    : QStringLiteral(" ") + T(clave_nivel);

  auto * barra = vista_->verticalScrollBar();
  const bool pegado = barra->value() >= barra->maximum() - 4;
  vista_->append(
    QStringLiteral("<span style=\"color:#888\">%1</span>"
      "<span style=\"color:%2\"><b>%3</b>  %4</span>")
    .arg(linea.fuente, QString::fromLatin1(color), marca, cuerpo.toHtmlEscaped()));
  // Solo seguir el final si ya se estaba en el final: si se esta leyendo mas
  // arriba, arrastrar es quitarle al operador lo que miraba.
  if (pegado) {
    barra->setValue(barra->maximum());
  }
}

void PanelRegistro::repintar()
{
  // A repaint happens every time a translation arrives, so it keeps the
  // operator's place: jumping to the end would take away the line being read.
  auto * barra = vista_->verticalScrollBar();
  const bool pegado = barra->value() >= barra->maximum() - 4;
  const int donde = barra->value();
  vista_->clear();
  for (const auto & l : lineas_) {
    escribir(l);
  }
  barra->setValue(pegado ? barra->maximum() : donde);
}

void PanelRegistro::vaciar()
{
  // Vaciarlo es una orden (`/clear`), no un boton: un boton ahi arriba se pulsa
  // sin querer y se lleva lo que acababa de pasar.
  lineas_.clear();
  vista_->clear();
}

void PanelRegistro::retraducir()
{
  repintar();
}

}  // namespace barc_gui
