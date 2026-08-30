#include "barc_gui/pestanas.hpp"

#include <QHBoxLayout>
#include <QSignalBlocker>
#include <QVBoxLayout>

#include "barc_gui/ventana.hpp"

namespace barc_gui
{

namespace
{
// Los botones de la cruceta son cuadrados y grandes: se pulsan mirando el
// brazo, no la pantalla, y un boton pequeno obliga a mirar donde se pincha.
constexpr int kLadoBoton = 34;

/// Como se llaman los tres ejes en cada sistema, y con que unidad.
/**
 * Un solo sitio para las dos cosas, porque el nombre del eje ES lo que se le
 * pide a `jog`. Tenerlos separados dejaria que la etiqueta dijese `rho`
 * mientras el boton pide `+x`, y esa clase de desacuerdo no da error: mueve el
 * brazo a otro sitio y parece que la maquina esta mal.
 *
 * `phi` sale en cilindricas y en esfericas. No es un descuido: en esfericas
 * d_phi con r y theta fijos describe el mismo circulo horizontal que en
 * cilindricas con rho y z fijos, asi que input_router lo resuelve por el mismo
 * camino y aqui basta con nombrarlo.
 */
struct Ejes
{
  const char * a;      // el par horizontal de la cruceta
  const char * b;      // el par vertical de la cruceta
  const char * c;      // la columna suelta
  const char * ua;     // unidad de cada uno, para las casillas de la meta
  const char * ub;
  const char * uc;
};

const Ejes & ejesDe(Sistema s)
{
  static const Ejes kCart{"X", "Y", "Z", " mm", " mm", " mm"};
  static const Ejes kCil{"rho", "phi", "Z", " mm", " °", " mm"};
  static const Ejes kEsf{"r", "theta", "phi", " mm", " °", " °"};
  switch (s) {
    case Sistema::Cilindrico: return kCil;
    case Sistema::Esferico: return kEsf;
    default: return kCart;
  }
}

/// El prefijo que `move` espera para cada sistema.
const char * prefijoDe(Sistema s)
{
  switch (s) {
    case Sistema::Cilindrico: return "cyl";
    case Sistema::Esferico: return "sph";
    default: return "cart";
  }
}

QString enMinuscula(const char * eje)
{
  return QString::fromLatin1(eje).toLower();
}

}  // namespace

PestanaMovimiento::PestanaMovimiento(Puente * puente)
: puente_(puente)
{
  auto * col = new QVBoxLayout(this);
  col->setContentsMargins(4, 6, 4, 4);
  col->setSpacing(6);

  // ---------------------------------------------------------------- ajustes
  // Marco y sistema JUNTOS y arriba del todo, porque los dos contestan a lo
  // mismo: respecto a que se esta trabajando. Es la pregunta que hay que
  // responder antes de tocar nada, y repartirla por la pantalla invitaba a
  // responder solo la mitad.
  //
  // El marco es lo que en este sistema significa absoluto o relativo:
  // `base_link` es una pose absoluta y `end_efector` un desplazamiento desde
  // donde esta ahora. Lo dicen con las mismas palabras MoveToPosition y
  // JogStep, para que la respuesta sea una sola en toda la maquina; por eso no
  // hay un segundo selector de "referencia" al lado diciendo lo mismo.
  g_ajustes_ = new QGroupBox();
  auto * rej = new QGridLayout(g_ajustes_);
  rej->setHorizontalSpacing(6);
  rej->setVerticalSpacing(3);

  e_marco_ = new QLabel();
  marco_ = new SinRueda();
  marco_->addItem(QStringLiteral("base_link"));
  marco_->addItem(QStringLiteral("end_efector"));
  connect(marco_, &QComboBox::currentTextChanged, this,
    [this](const QString & texto) {
      if (!poniendo_marco_) {
        puente_->pedir(QStringLiteral("set_frame"), texto);
      }
    });
  rej->addWidget(e_marco_, 0, 0);
  rej->addWidget(marco_, 0, 1, 1, 3);

  e_sistema_ = new QLabel();
  sistema_ = new SinRueda();
  connect(sistema_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {aplicarSistema(); anunciarModo();});
  rej->addWidget(e_sistema_, 1, 0);
  rej->addWidget(sistema_, 1, 1, 1, 3);

  // El paso va en DOS casillas porque input_router lleva dos: uno lineal en mm
  // y otro angular en grados. Una sola obligaria a elegir cual se esta tocando,
  // y equivocarse ahi mueve el brazo diez veces lo que se queria.
  e_paso_ = new QLabel();
  paso_mm_ = new QDoubleSpinBox();
  paso_mm_->setDecimals(2);
  paso_mm_->setRange(0.01, 500.0);
  paso_mm_->setValue(1.0);
  paso_mm_->setSuffix(QStringLiteral(" mm"));
  paso_deg_ = new QDoubleSpinBox();
  paso_deg_->setDecimals(2);
  paso_deg_->setRange(0.01, 90.0);
  paso_deg_->setValue(1.0);
  paso_deg_->setSuffix(QStringLiteral(" °"));
  for (auto * c : {paso_mm_, paso_deg_}) {
    c->setFocusPolicy(Qt::StrongFocus);   // la rueda no lo toca al pasar
    connect(c, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
      this, [this](double) {mandarPaso();});
  }

  por10_ = new QPushButton(QStringLiteral("×10"));
  entre10_ = new QPushButton(QStringLiteral("÷10"));
  por10_->setFixedWidth(40);
  entre10_->setFixedWidth(40);
  connect(por10_, &QPushButton::clicked, this, [this]() {escalarPaso(10.0);});
  connect(entre10_, &QPushButton::clicked, this, [this]() {escalarPaso(0.1);});

  rej->addWidget(e_paso_, 2, 0);
  rej->addWidget(paso_mm_, 2, 1);
  rej->addWidget(paso_deg_, 2, 2);
  auto * multi = new QHBoxLayout();
  multi->setSpacing(2);
  multi->addWidget(por10_);
  multi->addWidget(entre10_);
  rej->addLayout(multi, 2, 3);
  rej->setColumnStretch(1, 1);
  rej->setColumnStretch(2, 1);
  col->addWidget(g_ajustes_);

  // ------------------------------------------------------------ coordenadas
  g_coords_ = new QGroupBox();
  auto * cco = new QVBoxLayout(g_coords_);
  cco->setSpacing(3);
  posicion_ = new PanelPosicion();
  posicion_->setFlat(true);
  posicion_->setTitle(QString());
  cco->addWidget(posicion_);
  col->addWidget(g_coords_);

  // ---------------------------------------------------------------- cruceta
  g_cruceta_ = new QGroupBox();
  auto * cc = new QVBoxLayout(g_cruceta_);
  cc->setSpacing(4);
  cc->addWidget(construirCruceta());
  cc->addWidget(construirRotaciones());
  col->addWidget(g_cruceta_);

  // ----------------------------------------------------------------- juntas
  g_juntas_ = new QGroupBox();
  auto * cj = new QVBoxLayout(g_juntas_);
  cj->addWidget(construirJuntas());
  col->addWidget(g_juntas_);

  // ------------------------------------------------------------------ metas
  g_metas_ = new QGroupBox();
  auto * cm = new QGridLayout(g_metas_);
  cm->setHorizontalSpacing(6);
  cm->setVerticalSpacing(3);

  // Una casilla POR VARIABLE, con su nombre y su unidad delante. Un solo campo
  // de texto pediria recordar el orden y las unidades, y un numero en el sitio
  // equivocado no da error: manda el brazo a otro punto.
  for (int i = 0; i < 3; ++i) {
    e_meta_[i] = new QLabel();
    e_meta_[i]->setStyleSheet(QStringLiteral("color: #666;"));
    meta_[i] = new QDoubleSpinBox();
    meta_[i]->setDecimals(1);
    meta_[i]->setRange(-9999.0, 9999.0);
    meta_[i]->setFocusPolicy(Qt::StrongFocus);
    cm->addWidget(e_meta_[i], 0, i * 2);
    cm->addWidget(meta_[i], 0, i * 2 + 1);
  }

  orientar_ = new QCheckBox();
  cm->addWidget(orientar_, 1, 0, 1, 2);
  for (int i = 0; i < 3; ++i) {
    rpy_[i] = new QDoubleSpinBox();
    rpy_[i]->setDecimals(1);
    rpy_[i]->setRange(-180.0, 180.0);
    rpy_[i]->setSuffix(QStringLiteral(" °"));
    rpy_[i]->setFocusPolicy(Qt::StrongFocus);
    rpy_[i]->setEnabled(false);
    cm->addWidget(rpy_[i], 2, i * 2, 1, 2);
  }
  connect(orientar_, &QCheckBox::toggled, this, [this](bool on) {
      for (auto * c : rpy_) {
        c->setEnabled(on);
      }
    });

  e_camino_ = new QLabel();
  camino_ = new SinRueda();
  ir_meta_ = new QPushButton();
  connect(ir_meta_, &QPushButton::clicked, this, &PestanaMovimiento::mandarMeta);
  cm->addWidget(e_camino_, 3, 0);
  cm->addWidget(camino_, 3, 1, 1, 3);
  cm->addWidget(ir_meta_, 3, 5);

  // El punto ensenado se queda AL LADO, no en su lugar: un nombre sobrevive a
  // que la pieza se mueva en el banco, y unas coordenadas sobreviven a que
  // nadie haya ensenado nada todavia. Ninguno reemplaza al otro.
  e_punto_ = new QLabel();
  punto_ = new QLineEdit();
  ir_ = new QPushButton();
  auto pedir_ir = [this]() {
      puente_->pedir(QStringLiteral("goto"), punto_->text().trimmed());
    };
  connect(ir_, &QPushButton::clicked, this, pedir_ir);
  connect(punto_, &QLineEdit::returnPressed, this, pedir_ir);
  cm->addWidget(e_punto_, 4, 0);
  cm->addWidget(punto_, 4, 1, 1, 4);
  cm->addWidget(ir_, 4, 5);
  col->addWidget(g_metas_);

  col->addStretch(1);
  retraducir();
  aplicarSistema();
}

Sistema PestanaMovimiento::sistemaElegido() const
{
  const int i = sistema_->currentIndex();
  return i < 0 ? Sistema::Cartesiano : static_cast<Sistema>(i);
}

QPushButton * PestanaMovimiento::botonJog(const QString & etiqueta, const QString & eje)
{
  auto * b = new QPushButton(etiqueta);
  b->setFixedSize(kLadoBoton, kLadoBoton);
  b->setAutoRepeat(true);
  // Se repite mientras se mantiene, pero espaciado: motion_controller DESCARTA
  // un paso que llega mientras otro corre, asi que repetir mas rapido que un
  // paso solo tira peticiones al suelo y da la impresion de que la interfaz no
  // responde.
  b->setAutoRepeatDelay(400);
  b->setAutoRepeatInterval(250);
  // El eje viaja en el propio boton y no en la lambda: cambiar de sistema lo
  // reescribe, y una lambda con el nombre dentro habria quedado congelada en el
  // sistema que hubiera al construirla.
  b->setProperty("eje", eje);
  connect(b, &QPushButton::clicked, this, [this, b]() {
      puente_->pedir(QStringLiteral("jog"), b->property("eje").toString());
    });
  return b;
}

QWidget * PestanaMovimiento::construirCruceta()
{
  // La cruceta de bCNC sin las diagonales, y no por simplificar: una diagonal
  // son DOS peticiones de jog, y motion_controller descarta la segunda si la
  // primera sigue corriendo. El brazo se moveria en un solo eje sin que nada lo
  // dijera, que es peor que no ofrecerlo.
  auto * w = new QWidget();
  auto * rej = new QGridLayout(w);
  rej->setSpacing(3);

  auto etiqueta = []() {
      auto * l = new QLabel();
      l->setAlignment(Qt::AlignCenter);
      l->setStyleSheet(QStringLiteral("color: #666;"));
      return l;
    };

  e_eje_c_ = etiqueta();
  b_c_mas_ = botonJog(QStringLiteral("▲"), QStringLiteral("+z"));
  b_c_menos_ = botonJog(QStringLiteral("▼"), QStringLiteral("-z"));
  rej->addWidget(e_eje_c_, 0, 0);
  rej->addWidget(b_c_mas_, 1, 0);
  rej->addWidget(b_c_menos_, 3, 0);

  auto * hueco = new QLabel();
  hueco->setFixedWidth(10);
  rej->addWidget(hueco, 1, 1);

  e_eje_b_ = etiqueta();
  b_b_mas_ = botonJog(QStringLiteral("▲"), QStringLiteral("+y"));
  b_b_menos_ = botonJog(QStringLiteral("▼"), QStringLiteral("-y"));
  b_a_menos_ = botonJog(QStringLiteral("◀"), QStringLiteral("-x"));
  b_a_mas_ = botonJog(QStringLiteral("▶"), QStringLiteral("+x"));
  e_eje_a_ = etiqueta();
  rej->addWidget(e_eje_b_, 0, 3);
  rej->addWidget(b_b_mas_, 1, 3);
  rej->addWidget(b_b_menos_, 3, 3);
  rej->addWidget(b_a_menos_, 2, 2);
  rej->addWidget(b_a_mas_, 2, 4);
  rej->addWidget(e_eje_a_, 2, 3);

  rej->setColumnStretch(5, 1);
  return w;
}

QWidget * PestanaMovimiento::construirRotaciones()
{
  auto * w = new QWidget();
  auto * fila = new QHBoxLayout(w);
  fila->setSpacing(4);
  for (const char * eje : {"rx", "ry", "rz"}) {
    auto * etiqueta = new QLabel(QString::fromLatin1(eje).toUpper());
    etiqueta->setStyleSheet(QStringLiteral("color: #666;"));
    fila->addWidget(etiqueta);
    fila->addWidget(botonJog(QStringLiteral("−"),
      QStringLiteral("-") + QString::fromLatin1(eje)));
    fila->addWidget(botonJog(QStringLiteral("+"),
      QStringLiteral("+") + QString::fromLatin1(eje)));
  }
  fila->addStretch(1);
  return w;
}

QWidget * PestanaMovimiento::construirJuntas()
{
  // Esto NO es un lujo. Contra un tope articular la cinematica inversa no tiene
  // solucion vecina, se rechaza cada incremento cartesiano y el brazo parece
  // congelado sin motivo visible. Salir de ahi exige un movimiento articular, y
  // esta es la unica forma de pedirlo desde la pantalla.
  auto * w = new QWidget();
  auto * rej = new QGridLayout(w);
  rej->setSpacing(3);
  for (int i = 1; i <= 6; ++i) {
    const QString eje = QStringLiteral("j%1").arg(i);
    const int fila = (i - 1) / 3;
    const int base = ((i - 1) % 3) * 3;
    auto * etiqueta = new QLabel(QStringLiteral("J%1").arg(i));
    etiqueta->setStyleSheet(QStringLiteral("color: #666;"));
    rej->addWidget(etiqueta, fila, base);
    rej->addWidget(botonJog(QStringLiteral("−"), QStringLiteral("-") + eje),
      fila, base + 1);
    rej->addWidget(botonJog(QStringLiteral("+"), QStringLiteral("+") + eje),
      fila, base + 2);
  }
  return w;
}

void PestanaMovimiento::aplicarSistema()
{
  // Cambiar de sistema cambia QUE se pide, no solo como se lee: el mismo boton
  // de la derecha pide `+x` en cartesianas y `+rho` en cilindricas. Por eso se
  // renombran los ejes y se reescribe lo que manda cada boton a la vez, y en la
  // misma funcion: separarlo es como acaban diciendo cosas distintas.
  const Sistema s = sistemaElegido();
  const Ejes & e = ejesDe(s);

  e_eje_a_->setText(QString::fromLatin1(e.a));
  e_eje_b_->setText(QString::fromLatin1(e.b));
  e_eje_c_->setText(QString::fromLatin1(e.c));

  const QString a = enMinuscula(e.a), b = enMinuscula(e.b), c = enMinuscula(e.c);
  b_a_mas_->setProperty("eje", QStringLiteral("+") + a);
  b_a_menos_->setProperty("eje", QStringLiteral("-") + a);
  b_b_mas_->setProperty("eje", QStringLiteral("+") + b);
  b_b_menos_->setProperty("eje", QStringLiteral("-") + b);
  b_c_mas_->setProperty("eje", QStringLiteral("+") + c);
  b_c_menos_->setProperty("eje", QStringLiteral("-") + c);

  const char * unidades[3] = {e.ua, e.ub, e.uc};
  const char * nombres[3] = {e.a, e.b, e.c};
  for (int i = 0; i < 3; ++i) {
    e_meta_[i]->setText(QString::fromLatin1(nombres[i]));
    meta_[i]->setSuffix(QString::fromLatin1(unidades[i]));
  }
}

void PestanaMovimiento::mandarMeta()
{
  // Se compone la misma cadena que se escribiria a mano en la linea de comando.
  // Un camino distinto para la pantalla seria un segundo vocabulario que
  // mantener, y el primero en quedarse viejo.
  QString arg = QStringLiteral("%1:%2,%3,%4")
    .arg(QString::fromLatin1(prefijoDe(sistemaElegido())))
    .arg(meta_[0]->value(), 0, 'f', 1)
    .arg(meta_[1]->value(), 0, 'f', 1)
    .arg(meta_[2]->value(), 0, 'f', 1);
  if (orientar_->isChecked()) {
    arg += QStringLiteral(";rpy:%1,%2,%3")
      .arg(rpy_[0]->value(), 0, 'f', 1)
      .arg(rpy_[1]->value(), 0, 'f', 1)
      .arg(rpy_[2]->value(), 0, 'f', 1);
  }
  arg += camino_->currentIndex() == 1
    ? QStringLiteral(";lin") : QStringLiteral(";ptp");
  puente_->pedir(QStringLiteral("move"), arg);
}

void PestanaMovimiento::anunciarModo()
{
  // La referencia ya la dice el marco -- `base_link` absoluto, `end_efector`
  // relativo, en toda la maquina -- asi que aqui solo viaja el sistema. Un
  // segundo selector diciendo lo mismo con otras palabras solo daba ocasion de
  // que los dos discrepasen.
  const Sistema s = sistemaElegido();
  posicion_->ponerModo(false, s);
  emit modoCambio(false, s);
}

void PestanaMovimiento::ponerTcp(const LecturaTcp & tcp)
{
  posicion_->mostrar(tcp);
  // Las casillas de orientacion siguen a la punta mientras nadie las este
  // usando: asi dicen como esta la herramienta AHORA, y pedir un giro es
  // corregir un numero en vez de averiguarlo. En cuanto se marca la casilla
  // dejan de moverse solas, que es justo cuando alguien las esta escribiendo.
  if (tcp.valida && !orientar_->isChecked()) {
    const double v[3] = {tcp.rx, tcp.ry, tcp.rz};
    for (int i = 0; i < 3; ++i) {
      const QSignalBlocker b(rpy_[i]);
      rpy_[i]->setValue(v[i]);
    }
  }
}

void PestanaMovimiento::ponerOrigen(double x, double y, double z, bool puesto)
{
  posicion_->ponerOrigen(x, y, z, puesto);
}

void PestanaMovimiento::mandarPaso()
{
  puente_->pedir(QStringLiteral("set_jog_step"),
    QStringLiteral("%1").arg(paso_mm_->value()));
  puente_->pedir(QStringLiteral("set_jog_step"),
    QStringLiteral("deg:%1").arg(paso_deg_->value()));
}

void PestanaMovimiento::escalarPaso(double factor)
{
  // Los dos a la vez, como los multiplicadores de bCNC: quien pulsa ×10 quiere
  // moverse mas, no elegir en cual de las dos unidades.
  paso_mm_->setValue(paso_mm_->value() * factor);
  paso_deg_->setValue(paso_deg_->value() * factor);
}

void PestanaMovimiento::actualizar(const sim_interfaces::msg::SystemState & estado)
{
  // El desplegable ensena lo que el sistema dice que esta activo, no lo que se
  // pidio. Si mode_manager rechazo el cambio, esto vuelve solo al que habia y
  // el motivo esta en el registro.
  const QString activo = QString::fromStdString(estado.active_frame);
  if (!activo.isEmpty() && marco_->currentText() != activo) {
    poniendo_marco_ = true;
    const int i = marco_->findText(activo);
    if (i >= 0) {
      marco_->setCurrentIndex(i);
    }
    poniendo_marco_ = false;
  }
}

void PestanaMovimiento::retraducir()
{
  // Los desplegables se rellenan aqui y no en el constructor porque su
  // contenido es texto traducible: al cambiar de idioma hay que reescribirlo
  // sin perder lo que estuviera elegido.
  const int i_sis = sistema_->currentIndex();
  const int i_cam = camino_->currentIndex();
  {
    const QSignalBlocker b1(sistema_), b2(camino_);
    sistema_->clear();
    sistema_->addItem(T("sist_cartesiano"));
    sistema_->addItem(T("sist_cilindrico"));
    sistema_->addItem(T("sist_esferico"));
    sistema_->setCurrentIndex(i_sis < 0 ? 0 : i_sis);
    camino_->clear();
    camino_->addItem(T("mov_ptp"));
    camino_->addItem(T("mov_lin"));
    camino_->setCurrentIndex(i_cam < 0 ? 0 : i_cam);
  }

  g_ajustes_->setTitle(T("grupo_ajustes"));
  g_coords_->setTitle(T("grupo_coordenadas"));
  g_cruceta_->setTitle(T("grupo_jog"));
  g_juntas_->setTitle(T("grupo_jog_juntas"));
  g_metas_->setTitle(T("grupo_metas"));
  e_marco_->setText(T("mov_marco"));
  e_sistema_->setText(T("mov_sistema"));
  e_paso_->setText(T("mov_paso"));
  e_punto_->setText(T("mov_ensenado"));
  punto_->setPlaceholderText(T("mov_punto_pista"));
  ir_->setText(T("mov_ir"));
  ir_meta_->setText(T("mov_ir"));
  orientar_->setText(T("mov_orientacion"));
  orientar_->setToolTip(T("mov_orientacion_ayuda"));
  e_camino_->setText(T("mov_camino"));
  camino_->setToolTip(T("mov_camino_ayuda"));
  por10_->setToolTip(T("mov_paso_ayuda"));
  entre10_->setToolTip(T("mov_paso_ayuda"));
  posicion_->retraducir();
}

// ------------------------------------------------------------------ vacias
PestanaVacia::PestanaVacia(const char * clave_titulo)
: clave_titulo_(clave_titulo)
{
  auto * col = new QVBoxLayout(this);
  texto_ = new QLabel();
  texto_->setAlignment(Qt::AlignCenter);
  texto_->setWordWrap(true);
  texto_->setStyleSheet(QStringLiteral("color: #888;"));
  col->addStretch(1);
  col->addWidget(texto_);
  col->addStretch(2);
  retraducir();
}

void PestanaVacia::retraducir()
{
  texto_->setText(QStringLiteral("%1\n\n%2")
    .arg(T(clave_titulo_), T("pestana_pendiente")));
}

}  // namespace barc_gui
