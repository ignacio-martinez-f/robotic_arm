#include "barc_gui/pestanas.hpp"

#include <QHBoxLayout>
#include <QVBoxLayout>

#include "barc_gui/ventana.hpp"

namespace barc_gui
{

namespace
{
// Los botones de la cruceta son cuadrados y grandes: se pulsan mirando el
// brazo, no la pantalla, y un boton pequeno obliga a mirar donde se pincha.
constexpr int kLadoBoton = 34;
}  // namespace

PestanaMovimiento::PestanaMovimiento(Puente * puente)
: puente_(puente)
{
  auto * col = new QVBoxLayout(this);
  col->setContentsMargins(4, 6, 4, 4);
  col->setSpacing(6);

  // ---------------------------------------------------------------- ajustes
  g_ajustes_ = new QGroupBox();
  auto * rej = new QGridLayout(g_ajustes_);
  rej->setHorizontalSpacing(6);
  rej->setVerticalSpacing(3);

  e_marco_ = new QLabel();
  marco_ = new SinRueda();
  // Los dos que declara mode_manager. Que salgan en la lista no significa que
  // se acepten: quien decide es el, y lo que se pinta luego es su respuesta.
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

  // El paso va en DOS casillas porque input_router lleva dos: uno lineal en mm
  // y otro angular en grados. Una sola casilla obligaria a elegir cual se esta
  // tocando, y equivocarse ahi mueve el brazo diez veces lo que se queria.
  e_paso_ = new QLabel();
  paso_mm_ = new QDoubleSpinBox();
  paso_mm_->setDecimals(2);
  paso_mm_->setRange(0.01, 500.0);
  paso_mm_->setValue(1.0);
  paso_mm_->setSuffix(QStringLiteral(" mm"));
  paso_mm_->setFocusPolicy(Qt::StrongFocus);   // sin rueda al pasar por encima
  paso_deg_ = new QDoubleSpinBox();
  paso_deg_->setDecimals(2);
  paso_deg_->setRange(0.01, 90.0);
  paso_deg_->setValue(1.0);
  paso_deg_->setSuffix(QStringLiteral(" °"));
  paso_deg_->setFocusPolicy(Qt::StrongFocus);
  connect(paso_mm_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
    this, [this](double) {mandarPaso();});
  connect(paso_deg_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
    this, [this](double) {mandarPaso();});

  por10_ = new QPushButton(QStringLiteral("×10"));
  entre10_ = new QPushButton(QStringLiteral("÷10"));
  por10_->setFixedWidth(40);
  entre10_->setFixedWidth(40);
  connect(por10_, &QPushButton::clicked, this, [this]() {escalarPaso(10.0);});
  connect(entre10_, &QPushButton::clicked, this, [this]() {escalarPaso(0.1);});

  rej->addWidget(e_paso_, 1, 0);
  rej->addWidget(paso_mm_, 1, 1);
  rej->addWidget(paso_deg_, 1, 2);
  auto * multi = new QHBoxLayout();
  multi->setSpacing(2);
  multi->addWidget(por10_);
  multi->addWidget(entre10_);
  rej->addLayout(multi, 1, 3);
  rej->setColumnStretch(1, 1);
  rej->setColumnStretch(2, 1);
  col->addWidget(g_ajustes_);

  // ------------------------------------------------------------ coordenadas
  // Donde esta la punta, y bajo que convenio se lee. Aqui SI se elige: este es
  // el menu que las va a usar para escribir una meta. En la pestana de estado
  // las mismas dos cosas salen como etiqueta, porque alli solo se mira.
  g_coords_ = new QGroupBox();
  auto * cco = new QVBoxLayout(g_coords_);
  cco->setSpacing(3);

  posicion_ = new PanelPosicion();
  posicion_->setFlat(true);
  posicion_->setTitle(QString());
  cco->addWidget(posicion_);

  auto * sel = new QGridLayout();
  sel->setHorizontalSpacing(6);
  e_referencia_ = new QLabel();
  referencia_ = new SinRueda();
  e_sistema_ = new QLabel();
  sistema_ = new SinRueda();
  for (auto * c : {referencia_, sistema_}) {
    connect(c, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
      [this](int) {anunciarModo();});
  }
  sel->addWidget(e_referencia_, 0, 0);
  sel->addWidget(referencia_, 0, 1);
  sel->addWidget(e_sistema_, 1, 0);
  sel->addWidget(sistema_, 1, 1);
  sel->setColumnStretch(1, 1);
  cco->addLayout(sel);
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
  e_punto_ = new QLabel();
  punto_ = new QLineEdit();
  ir_ = new QPushButton();
  auto pedir_ir = [this]() {
      puente_->pedir(QStringLiteral("goto"), punto_->text().trimmed());
    };
  connect(ir_, &QPushButton::clicked, this, pedir_ir);
  connect(punto_, &QLineEdit::returnPressed, this, pedir_ir);
  cm->addWidget(e_punto_, 0, 0);
  cm->addWidget(punto_, 0, 1);
  cm->addWidget(ir_, 0, 2);
  cm->setColumnStretch(1, 1);
  col->addWidget(g_metas_);

  col->addStretch(1);
  retraducir();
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
  connect(b, &QPushButton::clicked, this,
    [this, eje]() {puente_->pedir(QStringLiteral("jog"), eje);});
  return b;
}

QWidget * PestanaMovimiento::construirCruceta()
{
  // La cruceta de bCNC sin las diagonales, y no por simplificar: una diagonal
  // son DOS peticiones de jog, y motion_controller descarta la segunda si la
  // primera sigue corriendo. El brazo se movaria en un solo eje sin que nada lo
  // dijera, que es peor que no ofrecerlo.
  auto * w = new QWidget();
  auto * rej = new QGridLayout(w);
  rej->setSpacing(3);

  auto * ez = new QLabel(QStringLiteral("Z"));
  ez->setAlignment(Qt::AlignCenter);
  ez->setStyleSheet(QStringLiteral("color: #666;"));
  rej->addWidget(ez, 0, 0);
  rej->addWidget(botonJog(QStringLiteral("▲"), QStringLiteral("+z")), 1, 0);
  rej->addWidget(botonJog(QStringLiteral("▼"), QStringLiteral("-z")), 3, 0);

  auto * hueco = new QLabel();
  hueco->setFixedWidth(10);
  rej->addWidget(hueco, 1, 1);

  auto * ey = new QLabel(QStringLiteral("Y"));
  ey->setAlignment(Qt::AlignCenter);
  ey->setStyleSheet(QStringLiteral("color: #666;"));
  rej->addWidget(ey, 0, 3);
  rej->addWidget(botonJog(QStringLiteral("▲"), QStringLiteral("+y")), 1, 3);
  rej->addWidget(botonJog(QStringLiteral("▼"), QStringLiteral("-y")), 3, 3);
  rej->addWidget(botonJog(QStringLiteral("◀"), QStringLiteral("-x")), 2, 2);
  rej->addWidget(botonJog(QStringLiteral("▶"), QStringLiteral("+x")), 2, 4);

  auto * ex = new QLabel(QStringLiteral("X"));
  ex->setAlignment(Qt::AlignCenter);
  ex->setStyleSheet(QStringLiteral("color: #666;"));
  rej->addWidget(ex, 2, 3);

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

void PestanaMovimiento::anunciarModo()
{
  const bool relativo = referencia_->currentIndex() == 1;
  const auto sistema = static_cast<Sistema>(sistema_->currentIndex());
  posicion_->ponerModo(relativo, sistema);
  emit modoCambio(relativo, sistema);
}

void PestanaMovimiento::ponerTcp(const LecturaTcp & tcp)
{
  posicion_->mostrar(tcp);
}

void PestanaMovimiento::ponerOrigen(double x, double y, double z)
{
  posicion_->ponerOrigen(x, y, z);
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
  const int i_ref = referencia_->currentIndex();
  const int i_sis = sistema_->currentIndex();
  {
    const QSignalBlocker b1(referencia_), b2(sistema_);
    referencia_->clear();
    referencia_->addItem(T("coord_absoluto"));
    referencia_->addItem(T("coord_relativo"));
    sistema_->clear();
    sistema_->addItem(T("sist_cartesiano"));
    sistema_->addItem(T("sist_cilindrico"));
    sistema_->addItem(T("sist_esferico"));
    referencia_->setCurrentIndex(i_ref < 0 ? 0 : i_ref);
    sistema_->setCurrentIndex(i_sis < 0 ? 0 : i_sis);
  }

  g_coords_->setTitle(T("grupo_coordenadas"));
  e_referencia_->setText(T("mov_referencia"));
  e_sistema_->setText(T("mov_sistema"));
  posicion_->retraducir();
  g_ajustes_->setTitle(T("grupo_ajustes"));
  g_cruceta_->setTitle(T("grupo_jog"));
  g_juntas_->setTitle(T("grupo_jog_juntas"));
  g_metas_->setTitle(T("grupo_metas"));
  e_marco_->setText(T("mov_marco"));
  e_paso_->setText(T("mov_paso"));
  e_punto_->setText(T("mov_punto"));
  punto_->setPlaceholderText(T("mov_punto_pista"));
  ir_->setText(T("mov_ir"));
  por10_->setToolTip(T("mov_paso_ayuda"));
  entre10_->setToolTip(T("mov_paso_ayuda"));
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
