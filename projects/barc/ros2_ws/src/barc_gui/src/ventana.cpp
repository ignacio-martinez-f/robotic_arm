#include "barc_gui/ventana.hpp"

#include <QActionGroup>
#include <QCheckBox>
#include <QButtonGroup>
#include <QDateTime>
#include <QDialog>
#include <QPainter>
#include <QTabBar>
#include <QToolBar>
#include <QVBoxLayout>
#include <QToolButton>
#include <QApplication>
#include <QCloseEvent>
#include <QFrame>
#include <QHBoxLayout>
#include <QIcon>
#include <QMenuBar>
#include <QMessageBox>
#include <QProcess>
#include <QScrollArea>
#include <QSplitter>
#include <QStatusBar>
#include <QVBoxLayout>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace barc_gui
{

namespace
{
constexpr int kAltoIconoMenu = 18;

// Holgura de la columna, repartida a los dos lados.
//
// El ancho sale del sizeHint, y un sizeHint es lo que un widget DICE que
// necesita. Entre decirlo y pintarlo caben una fuente distinta a la de aqui,
// una traduccion mas larga que la medida -- el ingles y el espanol no ocupan lo
// mismo y la ventana cambia de idioma en caliente -- o una barra vertical que
// aparece al crecer el contenido y se come su propio ancho. Cualquiera de las
// tres deja la columna un pelo corta, y un pelo corta se ve igual de mal que
// cincuenta pixeles corta.
constexpr int kHolguraColumna = 26;

/// La columna lateral: lo que pida su contenido, mas la holgura.
/**
 * Se anade en el sizeHint y no como margen del layout a proposito. Como margen
 * serian veintiseis pixeles de hueco alrededor de los paneles, que se ven; aqui
 * el ancho de mas entra DENTRO de la pestana, que es donde hace falta, y el
 * reparto lo hacen los estirados que ya tiene cada rejilla.
 *
 * Tambien en minimumSizeHint: si solo estuviera en el sizeHint, el divisor
 * podria encoger la columna por debajo y devolver el problema.
 */
class Columna : public QWidget
{
public:
  using QWidget::QWidget;

  QSize sizeHint() const override
  {
    QSize s = QWidget::sizeHint();
    s.setWidth(s.width() + kHolguraColumna);
    return s;
  }

  QSize minimumSizeHint() const override
  {
    QSize s = QWidget::minimumSizeHint();
    s.setWidth(s.width() + kHolguraColumna);
    return s;
  }
};

/// Un juego de iconos del paquete, en todos los tamanos que haya.
/**
 * Se cargan TODOS y Qt elige el que toque para cada sitio. Darle uno solo y
 * dejar que lo escale ensucia los bordes justo en los pequenos, que son los que
 * mas se miran. Si falta, se devuelve vacio: quedarse sin icono es cosmetico, y
 * una interfaz que no arranca por eso lo seria mucho menos.
 *
 */
/// El borde de la pagina: una raya de un pixel que se rompe bajo la pestana
/// puesta.
/**
 * Se dibuja A MANO porque por hoja de estilos no sale. Se intentaron dos vias
 * y las dos fallan, asi que conviene no volver a gastarlas:
 *
 *   - `border-bottom` en el QToolBar mas `margin-bottom` negativo en el boton
 *     marcado, para que lo tape. La barra IGNORA el margen negativo: medido en
 *     una captura, el boton sigue acabando tres pixeles por encima de la raya.
 *   - un `border-bottom` por boton, para que entre todos formen la raya. Deja
 *     la linea a trozos: se corta en el hueco entre botones y no llega al
 *     borde derecho de la ventana, donde ya no hay botones.
 *
 * Pintarla es cuatro lineas y no depende del estilo del escritorio.
 */
class LineaPagina : public QWidget
{
public:
  LineaPagina(const std::vector<QToolButton *> & botones, QWidget * padre)
  : QWidget(padre), botones_(botones)
  {
    setFixedHeight(1);
  }

protected:
  void paintEvent(QPaintEvent *) override
  {
    QPainter pintor(this);
    pintor.fillRect(rect(), QColor(0, 0, 0));
    for (auto * b : botones_) {
      if (!b->isChecked()) {
        continue;
      }
      // El hueco va entre los bordes laterales de la lengueta, no encima de
      // ellos: si se comieran, la pestana quedaria abierta por los lados y
      // dejaria de leerse como una lengueta.
      const int x = b->mapTo(window(), QPoint(0, 0)).x()
        - mapTo(window(), QPoint(0, 0)).x();
      pintor.fillRect(x + 1, 0, b->width() - 2, 1, palette().window());
    }
  }

private:
  std::vector<QToolButton *> botones_;
};

QIcon iconoDelPrograma()
{
  QIcon icono;
  try {
    const std::string carpeta =
      ament_index_cpp::get_package_share_directory("barc_gui") + "/icons/";
    for (int tam : {16, 32, 48, 64, 128, 256, 512}) {
      const QString ruta =
        QString::fromStdString(carpeta) + QStringLiteral("brazo6dof_%1.png").arg(tam);
      if (QFile::exists(ruta)) {
        icono.addFile(ruta, QSize(tam, tam));
      }
    }
  } catch (const std::exception &) {
    // Sin paquete instalado: se sigue sin icono.
  }
  return icono;
}
}  // namespace

Ventana::Ventana(Puente * puente)
: puente_(puente)
{
  // Se pone aunque el escritorio de esta maquina no lo respete -- probado: la
  // barra de tareas sigue ensenando el generico de Qt -- porque es la forma
  // correcta de decir cual es el icono de la ventana, y otro escritorio si lo
  // usara. Lo que NO se hace es perseguirlo con mas variantes de icono.
  setWindowIcon(iconoDelPrograma());

  // Antes de construir nada: los widgets piden su texto al nacer.
  t().cambiar(puente_->idiomaInicial());

  resize(1180, 780);
  construirMenus();

  auto * partido = new QSplitter(Qt::Horizontal);
  partido->addWidget(construirColumna());

  // El marco fijo de la vista es el mismo desde el que se mide la punta: dos
  // marcos distintos harian que el numero y el dibujo hablasen de origenes
  // distintos sin que nada lo anunciase.
  vista_ = new Vista(puente_->marcoBase(), puente_->marcoTcp());
  partido->addWidget(vista_);

  // SIN setSizes. El reparto sale de lo que cada lado pide: la columna se queda
  // en su sizeHint -- es Fixed en horizontal, asi que no estira -- y la vista 3D
  // se lleva todo lo demas por el factor de estirado. Darle aqui un ancho de
  // partida a la columna seria volver a poner el numero a mano que se acaba de
  // quitar, y ademas mentiria en cuanto una pestana creciese.
  partido->setStretchFactor(1, 1);
  setCentralWidget(partido);

  connect(puente_, &Puente::estadoRecibido, this, &Ventana::alRecibirEstado);
  connect(puente_, &Puente::eventoRecibido, this, &Ventana::alRecibirEvento);
  connect(puente_, &Puente::conexionCambio, this, &Ventana::alCambiarConexion);
  connect(puente_, &Puente::lineaPropia, this, &Ventana::alRecibirLineaPropia);
  connect(puente_, &Puente::alarmasCambiaron, this, &Ventana::alRecibirAlarmas);
  connect(puente_, &Puente::juntasCambiaron, this, &Ventana::alRecibirJuntas);
  connect(puente_, &Puente::tcpCambio, this, &Ventana::alRecibirTcp);
  connect(puente_, &Puente::nodosCambiaron, this, &Ventana::alRecibirNodos);
  connect(puente_, &Puente::traduccionesListas, this, &Ventana::alLlegarTraducciones);
  connect(puente_, &Puente::puertoCambio, this, &Ventana::alRecibirPuerto);
  // Sin puerto conectado no hay /robot_description que dibujar, y un visor
  // negro sin explicacion parece roto (D15.6): la vista lo dice ella misma.
  connect(puente_, &Puente::puertoCambio, vista_, &Vista::alRecibirPuerto);
  // Cada conexion es una sesion (D16): RViz reinicia su tiempo. Por la cola
  // de Qt a proposito, como la fase, para que las dos lleguen en el orden en
  // que Puente las emite: primero la sesion, luego la fase que enciende el
  // modelo. resetTime() es de RViz y solo se llama en el hilo de Qt.
  connect(puente_, &Puente::sesionNueva, vista_, &Vista::alEmpezarSesion,
    Qt::QueuedConnection);

  // La burbuja de alarmas se construye ya, aunque no se ensene: crearla al
  // pulsar la haria aparecer con retraso justo cuando corre prisa.
  dialogo_ = new DialogoAlarmas(this, puente_, !puente_->ordenReiniciar().isEmpty());
  connect(dialogo_, &DialogoAlarmas::borrarPedido, this,
    [this]() {puente_->pedir(QStringLiteral("clear_alarm"));});
  connect(dialogo_, &DialogoAlarmas::reinicioPedido, this, &Ventana::reiniciarCapa);

  // La esquina repite la posicion para tenerla a la vista con cualquier
  // pestana abierta, no solo con la de estado.
  esquina_ = new QLabel();
  esquina_->setFont(mono(9));
  statusBar()->addPermanentWidget(esquina_);

  // A la derecha del todo, y del mismo color que las coordenadas de al lado:
  // en gris no se leia. Sirve para notar cuando la vista se atasca, que es
  // justo cuando uno duda de si se ha parado el brazo o solo el dibujo.
  fps_ = new QLabel();
  fps_->setFont(mono(9));
  statusBar()->addPermanentWidget(fps_);
  connect(vista_, &Vista::fpsCambio, this, &Ventana::alCambiarFps);

  retraducir();
}

// ------------------------------------------------------------------ menus
void Ventana::construirMenus()
{
  // UNA sola tira arriba con todo: el icono, los desplegables y las pestanas.
  //
  // Es un QToolBar y no la barra de menus, y eso fue a la tercera. Lo que no
  // funciona, por si alguien lo vuelve a intentar:
  //
  //   1. Un QAction marcable en QMenuBar. La hoja de estilos de Qt NO admite
  //      `:checked` sobre `QMenuBar::item` -- solo `:selected` y `:pressed` --
  //      asi que el marcado se ve mientras el raton esta encima y se apaga al
  //      soltar, haga uno lo que haga con el estilo.
  //   2. Un QToolButton dentro de un QWidgetAction anadido a QMenuBar. Ocupa
  //      su sitio y NO SE PINTA: en la barra queda un hueco en blanco entre
  //      Archivo y Extras. Se vio en una captura de la ventana de verdad.
  //
  // Un QToolBar esta hecho para llevar QToolButton, respeta `:checked` y da
  // exactamente la tira que se buscaba. Los desplegables siguen siendo QMenu;
  // lo unico que cambia es quien los abre.
  auto * barra = new QToolBar(this);
  barra->setObjectName(QStringLiteral("barra_superior"));
  barra->setMovable(false);
  barra->setFloatable(false);
  barra->setToolButtonStyle(Qt::ToolButtonTextOnly);
  barra->setStyleSheet(QStringLiteral(
      "QToolBar { border: none; spacing: 2px; padding: 3px 2px 0px 2px; }"
      "QToolButton { padding: 5px 10px; border: 1px solid transparent;"
      "  border-radius: 3px; background: transparent; }"
      "QToolButton:hover { background: #e2e2e2; }"
      // La marcada ROMPE esa raya. Su lado de abajo no falta: se pinta del
      // color del fondo y baja un pixel de mas -- el margen negativo -- para
      // tapar el borde de la pagina justo donde ella esta. Asi la pestana y el
      // panel son una sola superficie continua y las demas se quedan detras,
      // que es lo que hace una lengueta de carpeta.
      //
      // Pintar el fondo en vez de dejar el lado transparente importa: con
      // transparente se veria la raya negra por debajo y la continuidad se
      // rompe justo donde tiene que estar entera.
      "QToolButton:checked { background: palette(window);"
      "  border: 1px solid #000000; border-bottom-color: palette(window);"
      "  border-top-left-radius: 4px; border-top-right-radius: 4px;"
      "  border-bottom-left-radius: 0px; border-bottom-right-radius: 0px; }"
      "QToolButton:checked:hover { background: palette(window); }"
      "QToolButton::menu-indicator { image: none; }"));
  // La tira es la barra MAS la raya, pegadas y sin separacion, puestas donde
  // iria la barra de menus. Asi la raya queda inmediatamente debajo de los
  // botones y la lengueta puede romperla.
  auto * tira = new QWidget();
  auto * col_tira = new QVBoxLayout(tira);
  col_tira->setContentsMargins(0, 0, 0, 0);
  col_tira->setSpacing(0);
  col_tira->addWidget(barra);
  setMenuWidget(tira);

  // El icono, a la izquierda del todo y en la misma fila. El nombre no se
  // repite: ya lo lleva la barra de titulo.
  auto * marca = new QLabel();
  marca->setContentsMargins(6, 0, 8, 0);
  const QPixmap pm = iconoDelPrograma().pixmap(QSize(kAltoIconoMenu, kAltoIconoMenu));
  if (!pm.isNull()) {
    marca->setPixmap(pm);
  }
  barra->addWidget(marca);

  // Un desplegable de la tira: por fuera se comporta como una entrada de menu.
  auto colgar = [barra](QMenu * menu) {
      auto * b = new QToolButton();
      b->setMenu(menu);
      b->setPopupMode(QToolButton::InstantPopup);
      b->setAutoRaise(true);
      b->setFocusPolicy(Qt::NoFocus);
      barra->addWidget(b);
      return b;
    };

  // ------------------------------------------------------------- Archivo
  m_archivo_ = new QMenu(this);
  b_archivo_ = colgar(m_archivo_);

  m_idioma_ = m_archivo_->addMenu(QString());
  auto * grupo = new QActionGroup(this);
  grupo->setExclusive(true);
  for (std::size_t i = 0; i < kNumIdiomas; ++i) {
    const auto idioma = static_cast<Idioma>(i);
    auto * accion = new QAction(nombre(idioma), this);
    accion->setCheckable(true);
    accion->setChecked(idioma == t().idioma());
    connect(accion, &QAction::triggered, this, [this, idioma]() {cambiarIdioma(idioma);});
    grupo->addAction(accion);
    m_idioma_->addAction(accion);
    a_idioma_[i] = accion;
  }

  a_salir_ = new QAction(this);
  a_salir_->setShortcut(QKeySequence(QStringLiteral("Ctrl+Q")));
  connect(a_salir_, &QAction::triggered, this, &Ventana::close);
  m_archivo_->addSeparator();
  m_archivo_->addAction(a_salir_);

  // ------------------------------------------------------------ pestanas
  // Van AQUI y no en una fila aparte: son navegacion igual que Archivo o
  // Ayuda, y tenerlas a dos alturas parte la barra en dos cosas que hacen lo
  // mismo. El orden es el del trabajo: como esta el brazo, moverlo, lo que se
  // le manda hacer solo, y con que.
  //
  // Marcables y en grupo exclusivo, asi que la tira dice en cual estas. Un
  // selector que no ensena lo seleccionado obliga a mirar el contenido para
  // saberlo.
  auto * grupo_contextos = new QButtonGroup(this);
  grupo_contextos->setExclusive(true);
  for (int i = 0; i < 4; ++i) {
    auto * b = new QToolButton();
    b->setCheckable(true);
    b->setAutoRaise(true);
    b->setFocusPolicy(Qt::NoFocus);
    grupo_contextos->addButton(b, i);
    connect(b, &QToolButton::clicked, this, [this, i]() {ribbon_->setCurrentIndex(i);});
    barra->addWidget(b);
    contextos_.push_back(b);
  }
  contextos_[0]->setChecked(true);

  // La raya va DESPUES de crear los botones: necesita saber cuales son para
  // dejarle el hueco al que este puesto.
  auto * linea = new LineaPagina(contextos_, tira);
  col_tira->addWidget(linea);
  for (auto * b : contextos_) {
    connect(b, &QToolButton::toggled, linea,
      [linea](bool) {linea->update();});
  }

  // -------------------------------------------------------------- Extras
  // Lo que no es conducir el brazo pero se pide desde aqui. Hoy solo la
  // ventana de Gazebo; el sitio existe porque va a haber mas.
  m_extras_ = new QMenu(this);
  b_extras_ = colgar(m_extras_);
  a_gazebo_ = m_extras_->addAction(QString());
  connect(a_gazebo_, &QAction::triggered, this, &Ventana::abrirGazebo);
  // Si la instalacion no ha dicho como se abre, no se ofrece. Igual que el
  // apagado y el reinicio: no se adivina.
  a_gazebo_->setEnabled(!puente_->ordenGazebo().isEmpty());

  // --------------------------------------------------------------- Ayuda
  m_ayuda_ = new QMenu(this);
  b_ayuda_ = colgar(m_ayuda_);
  a_acerca_ = new QAction(this);
  connect(a_acerca_, &QAction::triggered, this, &Ventana::acercaDe);
  m_ayuda_->addAction(a_acerca_);
}

// --------------------------------------------------------------- columna
QWidget * Ventana::conScroll(QWidget * contenido)
{
  // El contenido de una pestana se desplaza; el marco no crece. Sin esto, un
  // panel que aparece estira la ventana, y la ventana acaba saliendose de la
  // pantalla justo cuando algo va mal.
  auto * scroll = new QScrollArea();
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  scroll->setWidget(contenido);
  return scroll;
}

QWidget * Ventana::construirPestanaEstado()
{
  auto * w = new QWidget();
  auto * col = new QVBoxLayout(w);
  col->setContentsMargins(4, 6, 4, 4);
  col->setSpacing(6);

  modo_ = new PanelModo([this](const QString & s) {return puente_->texto(s);});
  connect(modo_, &PanelModo::pulsado, this, &Ventana::verAlarmaBloqueante);
  col->addWidget(modo_);

  alarmas_ = new PanelAlarmas();
  connect(alarmas_, &PanelAlarmas::pulsada, this, &Ventana::verAlarmas);
  col->addWidget(alarmas_);

  // El enlace va antes que la posicion: este menu dice COMO esta el brazo, y
  // donde esta es secundario aqui.
  enlace_ = new PanelEnlace(puente_->redDelBrazo(),
    [this](const QString & s) {return puente_->texto(s);});
  // Abrir, cerrar y volver a buscar son acciones de la puerta, como el paro.
  // Nada se pinta por pulsarlas: el panel cambia cuando /link_state lo diga.
  connect(enlace_, &PanelEnlace::abrirPedido, this, [this](int puerto, QString opcion) {
      QString arg = palabraPuerto(puerto);
      if (!opcion.isEmpty()) {
        arg += QLatin1Char(' ') + opcion;
      }
      puente_->pedir(QStringLiteral("connect"), arg);
    });
  connect(enlace_, &PanelEnlace::cerrarPedido, this,
    [this]() {puente_->pedir(QStringLiteral("disconnect"));});
  connect(enlace_, &PanelEnlace::buscarPedido, this,
    [this](int puerto) {puente_->pedir(QStringLiteral("rescan"), palabraPuerto(puerto));});
  // Abrir la carpeta de mundos es cosa del escritorio, no del brazo: la
  // pantalla lo hace sola, con la ruta que publica link_manager (D15.2).
  connect(enlace_, &PanelEnlace::mundosPedido, this,
    [this]() {puente_->abrirCarpetaMundos();});
  col->addWidget(enlace_);

  posicion_ = new PanelPosicion();
  col->addWidget(posicion_);

  juntas_ = new PanelJuntas();
  col->addWidget(juntas_);

  // Los nodos son diagnostico: util cuando algo va mal, ruido el resto del
  // tiempo. Detras de un interruptor en vez de fuera del programa.
  avanzado_ = new QCheckBox();
  col->addWidget(avanzado_);
  nodos_ = new PanelNodos([this](const QString & s) {return puente_->texto(s);});
  nodos_->setVisible(false);
  connect(avanzado_, &QCheckBox::toggled, nodos_, &QWidget::setVisible);
  col->addWidget(nodos_);

  col->addStretch(1);
  return w;
}

QWidget * Ventana::construirColumna()
{
  auto * w = new Columna();
  // SIN TOPE DE ANCHO, y esa es toda la regla: la columna pide lo que su
  // contenido necesita. Lo tuvo -- 500 px escritos a mano -- y el problema no
  // era el numero sino tenerlo: habia que subirlo cada vez que una pestana
  // crecia, y el dia que no se subia lo que sobraba se recortaba sin avisar.
  // Medido con la pestana de Movimiento terminada, pedia 547: la rejilla de
  // metas se salia 47 px y no habia forma de verlo salvo mirando la ventana.
  //
  // Fixed en horizontal: el ancho ES el sizeHint, ni mas ni menos. Un
  // QTabWidget toma el de su pagina MAS ancha, no el de la que se este viendo,
  // y eso aqui viene bien por partida doble -- la columna no cambia de anchura
  // al cambiar de pestana, que seria mover los paneles bajo el raton de quien
  // esta trabajando; y Rutas y Herramienta, cuando dejen de ser marcadores,
  // entraran con el ancho que necesiten sin que haya que tocar nada de aqui.
  w->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Preferred);
  auto * col = new QVBoxLayout(w);
  col->setContentsMargins(2, 2, 2, 2);
  col->setSpacing(6);

  ribbon_ = new QTabWidget();
  ribbon_->setDocumentMode(true);
  // Sin su fila de pestanas: quien las elige es la barra de arriba. Se queda
  // por el apilado, que es lo unico que hacia falta de el.
  ribbon_->tabBar()->hide();
  ribbon_->addTab(conScroll(construirPestanaEstado()), QString());
  // SIN conScroll: esta pestana lleva su propio scroll dentro, porque el
  // banner del modo va anclado fuera de el. Envolverla en otro daria dos areas
  // que se desplazan, una dentro de la otra.
  movimiento_ = new PestanaMovimiento(puente_);
  // El panel no alcanza el registro por su cuenta, y darle uno propio seria un
  // segundo sitio donde salen mensajes.
  connect(movimiento_, &PestanaMovimiento::aviso, this,
    [this](int nivel, QString clave, QString a1, QString a2) {
      registro_->anadirPropia(nivel, clave, a1, a2);
    });
  // Cambiar de unidad es como cambiar de idioma: se repinta la ventana entera,
  // porque hay angulos en la pestana de estado y en la de movimiento y los dos
  // tienen que decir lo mismo.
  connect(movimiento_, &PestanaMovimiento::unidadCambio, this,
    [this]() {retraducir();});
  ribbon_->addTab(movimiento_, QString());
  // Vacias a proposito, y puestas ya: el sitio de cada cosa se decide una vez.
  // Una pestana que aparece a mitad de camino mueve todas las demas cuando el
  // operador ya se habia aprendido donde estaban.
  ribbon_->addTab(conScroll(new PestanaVacia("pestana_rutas")), QString());
  ribbon_->addTab(conScroll(new PestanaVacia("pestana_herramienta")), QString());
  col->addWidget(ribbon_, 1);

  // Todo lo que va debajo de esta raya es permanente: no cambia al cambiar de
  // pestana y no se desplaza con el scroll. La raya lo dice sin explicarlo.
  auto * raya = new QFrame();
  raya->setFrameShape(QFrame::HLine);
  raya->setFrameShadow(QFrame::Sunken);
  col->addSpacing(2);
  col->addWidget(raya);
  col->addSpacing(2);

  auto * botones = new QHBoxLayout();
  botones->setSpacing(4);
  b_home_ = new QPushButton();
  connect(b_home_, &QPushButton::clicked, this,
    [this]() {puente_->pedir(QStringLiteral("home"));});
  botones->addWidget(b_home_);
  b_cero_ = new QPushButton();
  // Siempre poner, nunca quitar: marcarlo otra vez lo REDEFINE, que es lo que
  // se hace de verdad. Volver al absoluto no es una operacion.
  connect(b_cero_, &QPushButton::clicked, this,
    [this]() {puente_->pedir(QStringLiteral("set_zero"));});
  botones->addWidget(b_cero_);
  col->addLayout(botones);

  // Un cero POR EJE, debajo del cero entero y encima del paro. Asi se amarra
  // una pieza de verdad: se toca una cara con la punta y se pone a cero solo
  // esa coordenada, luego otra cara y otro eje. Marcar siempre los tres
  // obligaria a colocar la punta en una esquina exacta que a menudo no existe
  // ni se alcanza, y de ahi salen los ceros puestos a ojo.
  //
  // Con la nomenclatura de una fresadora -- X=0 -- porque es la que ya se tiene
  // en la cabeza y no hace falta explicarla. Van pegados al boton de cero
  // entero, que es lo que los contextualiza.
  auto * ceros = new QHBoxLayout();
  ceros->setSpacing(4);
  static const char * const kEjeCero[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    const QString eje = QString::fromLatin1(kEjeCero[i]);
    auto * b = new QPushButton(eje.toUpper() + QStringLiteral("=0"));
    connect(b, &QPushButton::clicked, this,
      [this, eje]() {puente_->pedir(QStringLiteral("set_zero"), eje);});
    b_cero_eje_[i] = b;
    ceros->addWidget(b);
  }
  col->addLayout(ceros);

  // Siempre visible, nunca deshabilitado. Un paro que se puede apagar no es un
  // paro, y uno al que hay que ir a buscar a una pestana, tampoco.
  paro_ = new QPushButton();
  paro_->setMinimumHeight(56);
  connect(paro_, &QPushButton::clicked, this, &Ventana::paroPulsado);
  col->addWidget(paro_);

  registro_ = new PanelRegistro([this](const QString & s) {return puente_->texto(s);});
  col->addWidget(registro_);

  comando_ = new LineaComando();
  connect(comando_, &QLineEdit::returnPressed, this, &Ventana::mandarComando);
  col->addWidget(comando_);

  return w;
}

// ------------------------------------------------------------------ datos
void Ventana::alRecibirEstado(barc_interfaces::msg::SystemState::ConstSharedPtr estado)
{
  ultimo_ = *estado;
  hay_estado_ = true;
  modo_->actualizar(ultimo_);
  enlace_->actualizar(ultimo_);
  // El cero de trabajo lo pone el sistema, no esta ventana. Aqui solo se
  // guarda para poder restarlo cuando el menu de movimiento pida relativo.
  movimiento_->actualizar(ultimo_);
  posicion_->ponerCeroMaquina(ultimo_.machine_origin[0] * 1000.0,
    ultimo_.machine_origin[1] * 1000.0, ultimo_.machine_origin[2] * 1000.0);
  posicion_->ponerOrigen(ultimo_.work_origin[0] * 1000.0,
    ultimo_.work_origin[1] * 1000.0, ultimo_.work_origin[2] * 1000.0,
    ultimo_.work_origin_set);
  // El estado trae la alarma LEVANTADA, que puede no estar en /active_alarms.
  refrescarAlarmas();

  if (ultimo_.estop_latched != paro_enclavado_) {
    paro_enclavado_ = ultimo_.estop_latched;
    retraducir();
  }
  barraEstado();
}

void Ventana::alRecibirEvento(barc_interfaces::msg::EventLog::ConstSharedPtr evento)
{
  registro_->anadir(*evento);
}

void Ventana::alCambiarConexion(bool conectada)
{
  if (!conectada) {
    hay_estado_ = false;
    modo_->desconectado();
    enlace_->desconectado();
    barraEstado();
    return;
  }
  // Vuelve /system_state -- la capa se reinicio, o paso un bache de DDS --
  // (E-16). /link_state no se republica en un CONNECTED estable, asi que no
  // llegara otra que repinte el panel y la vista: se repintan con la ultima.
  // Sin ninguna todavia no hay nada que repintar, y no se inventa.
  if (hay_puerto_) {
    enlace_->actualizarPuerto(puerto_);
    vista_->alRecibirPuerto(puerto_);
  }
}

void Ventana::alRecibirPuerto(barc_gui::EstadoPuerto puerto)
{
  puerto_ = puerto;
  hay_puerto_ = true;
  enlace_->actualizarPuerto(puerto);
  // El titulo sigue al puerto: BARC Sim con el simulador, BARC con el resto.
  if (puerto.puerto != puerto_actual_) {
    puerto_actual_ = puerto.puerto;
    retraducir();
  }
}

void Ventana::alRecibirAlarmas(barc_interfaces::msg::ActiveAlarms::ConstSharedPtr alarmas)
{
  condiciones_ = alarmas->alarms;
  refrescarAlarmas();
}

void Ventana::refrescarAlarmas()
{
  // Lo que hay que atender son DOS cosas distintas, y hacen falta las dos.
  // /active_alarms dice que condiciones se ven en este instante; SystemState
  // dice cual esta LEVANTADA. Cuando una condicion se va -- se relanza el nodo
  // que faltaba -- la lista se vacia pero la alarma sigue en pie esperando un
  // clear_alarm, porque este sistema no da por visto un fallo solo porque haya
  // dejado de ocurrir.
  //
  // Alimentar el recuadro solo de la lista hacia que dijese "sin alarmas" con
  // una alarma puesta y el brazo esperando que alguien la borrase.
  using E = barc_interfaces::msg::SystemState;
  std::vector<barc_interfaces::msg::Alarm> mostrar = condiciones_;
  if (hay_estado_ && ultimo_.alarm_cause != E::ALARM_NONE) {
    bool repetida = false;
    for (const auto & a : mostrar) {
      if (a.cause == ultimo_.alarm_cause) {
        repetida = true;
      }
    }
    if (!repetida) {
      barc_interfaces::msg::Alarm levantada;
      levantada.cause = ultimo_.alarm_cause;
      levantada.severity = ultimo_.alarm_severity;
      levantada.detail = ultimo_.alarm_detail;
      levantada.action = ultimo_.alarm_action;
      mostrar.push_back(levantada);
    }
  }
  activas_ = mostrar;
  alarmas_->actualizar(mostrar);
  // Si ya esta abierta, se refresca sola: una burbuja abierta que no se entera
  // de que la alarma cambio es peor que no tenerla.
  if (dialogo_->isVisible()) {
    dialogo_->mostrar(mostrar);
  }
}

void Ventana::verAlarmas()
{
  dialogo_->mostrar(activas_);
  dialogo_->show();
  dialogo_->raise();
}

void Ventana::verAlarmaBloqueante()
{
  // Desde el banner: solo la que esta impidiendo mover. Las demas, si las hay,
  // estan en su recuadro. Meterlas todas aqui confundiria "por que no se
  // mueve" con "que mas pasa".
  using E = barc_interfaces::msg::SystemState;
  std::vector<barc_interfaces::msg::Alarm> bloqueantes;
  for (const auto & a : activas_) {
    if (a.severity != E::SEVERITY_NOTICE) {
      bloqueantes.push_back(a);
    }
  }
  dialogo_->mostrar(bloqueantes.empty() ? activas_ : bloqueantes);
  dialogo_->show();
  dialogo_->raise();
}

void Ventana::alRecibirJuntas(barc_gui::LecturaJuntas juntas)
{
  juntas_->actualizar(juntas);
  movimiento_->ponerJuntas(juntas);
}

void Ventana::alRecibirTcp(barc_gui::LecturaTcp tcp)
{
  tcp_ = tcp;
  refrescarPosicion();
}

void Ventana::refrescarPosicion()
{
  // Se cuenta una vez y se pinta en los dos sitios. El panel y la esquina
  // tienen que decir lo mismo; calcularlo dos veces es como acaban diciendo
  // cosas distintas.
  esquina_->setText(posicion_->mostrar(tcp_));
  movimiento_->ponerTcp(tcp_);
}

void Ventana::alRecibirNodos(barc_gui::LecturaNodos nodos)
{
  nodos_->actualizar(nodos);
  enlace_->edad(puente_->segundosSinEstado());
  seguirReinicio(nodos);
}

void Ventana::alCambiarFps(double fps)
{
  fps_->setText(T("vista_fps").arg(fps, 0, 'f', 0));
}

void Ventana::abrirGazebo()
{
  // Se lanza desapegado y no se espera: es una ventana del simulador, no una
  // orden al brazo. Cerrarla despues no para la simulacion -- el servidor sigue
  // publicando /joint_states, que es lo unico que el vigilante mira -- asi que
  // esto se puede abrir y cerrar tantas veces como haga falta.
  registro_->anadirPropia(0, QStringLiteral("extras_gazebo_va"),
    QString(), QString());
  lanzarDesapegado(puente_->ordenGazebo());
}

void Ventana::alLlegarTraducciones()
{
  // Solo lo que pinta texto ajeno. Repintar la ventana entera funcionaria
  // igual y tiraria el foco de la linea de comando cada vez que el sistema
  // dijese algo nuevo.
  if (hay_estado_) {
    modo_->actualizar(ultimo_);
  }
  if (dialogo_->isVisible()) {
    dialogo_->mostrar(activas_);
  }
  registro_->retraducir();
  // The link and node panels also show link_manager's and the heartbeats'
  // own words; both repaint without rebuilding their lists.
  enlace_->repintarAjeno();
  nodos_->retraducir();
}

void Ventana::alRecibirLineaPropia(int nivel, QString clave, QString a1, QString a2)
{
  registro_->anadirPropia(nivel, clave, a1, a2);
}

// -------------------------------------------------------------- traduccion
void Ventana::cambiarIdioma(Idioma idioma)
{
  if (!t().cambiar(idioma)) {
    return;
  }
  // El puente tiene que saberlo ANTES de repintar: su cache va por (texto,
  // idioma), asi que la primera pasada pide lo que le falte en el idioma nuevo
  // y la segunda -- la que dispara traduccionesListas -- ya lo encuentra.
  puente_->ponerIdioma(idioma);
  retraducir();
}

void Ventana::retraducir()
{
  // Contra el simulador el programa se llama BARC Sim. No esta escrito aqui: lo
  // dice el puerto que publica /link_state, porque este mismo programa corre
  // contra el brazo real y el puerto se elige en marcha (D15).
  const char * clave_titulo =
    (puerto_actual_ == EstadoPuerto::SIM) ? "titulo_sim" : "titulo";
  setWindowTitle(T(clave_titulo));

  m_archivo_->setTitle(T("menu_archivo"));
  b_archivo_->setText(T("menu_archivo"));
  m_idioma_->setTitle(T("menu_idioma"));
  a_salir_->setText(T("menu_salir"));
  m_extras_->setTitle(T("menu_extras"));
  b_extras_->setText(T("menu_extras"));
  a_gazebo_->setText(T("extras_gazebo"));
  a_gazebo_->setToolTip(T("extras_gazebo_ayuda"));
  m_ayuda_->setTitle(T("menu_ayuda"));
  b_ayuda_->setText(T("menu_ayuda"));
  a_acerca_->setText(T("menu_acerca"));
  a_idioma_[static_cast<std::size_t>(t().idioma())]->setChecked(true);

  static const char * kContextos[] = {
    "pestana_estado", "pestana_movimiento", "pestana_rutas", "pestana_herramienta"};
  for (std::size_t i = 0; i < contextos_.size(); ++i) {
    contextos_[i]->setText(T(kContextos[i]));
    ribbon_->setTabText(static_cast<int>(i), T(kContextos[i]));
  }
  movimiento_->retraducir();
  b_home_->setText(T("boton_home"));
  b_home_->setToolTip(T("home_ayuda"));
  b_cero_->setText(T("boton_cero"));
  b_cero_->setToolTip(T("cero_ayuda"));
  for (auto * b : b_cero_eje_) {
    b->setToolTip(T("cero_eje_ayuda"));
  }

  static const QString kRojo = QStringLiteral(
    "QPushButton { background: #a4161a; color: white; font-size: 14pt;"
    " font-weight: bold; border: none; border-radius: 4px; }"
    "QPushButton:hover { background: #c1272d; }");
  static const QString kVerde = QStringLiteral(
    "QPushButton { background: #2d6a4f; color: white; font-size: 14pt;"
    " font-weight: bold; border: none; border-radius: 4px; }"
    "QPushButton:hover { background: #3d8a66; }");
  paro_->setText(paro_enclavado_ ? T("rearmar") : T("paro"));
  paro_->setStyleSheet(paro_enclavado_ ? kVerde : kRojo);

  comando_->setPlaceholderText(T("cmd_pista"));
  comando_->setToolTip(T("cmd_ayuda"));
  vista_->retraducir();
  posicion_->retraducir();

  avanzado_->setText(T("avanzado"));

  modo_->retraducir();
  alarmas_->retraducir();
  dialogo_->retraducir();
  enlace_->retraducir();
  juntas_->retraducir();
  nodos_->retraducir();
  registro_->retraducir();
  refrescarPosicion();
  barraEstado();
}

void Ventana::barraEstado()
{
  if (!hay_estado_) {
    statusBar()->showMessage(puente_->huboConexion() ? T("sin_estado") : T("esperando"));
    return;
  }
  statusBar()->clearMessage();
}

// ----------------------------------------------------------------- ordenes
void Ventana::paroPulsado()
{
  // Un solo comando para las dos cosas: input_router mira el estado y decide si
  // esto es un paro o un rearme. Decidirlo aqui seria una segunda opinion sobre
  // algo ya decidido en otro sitio.
  puente_->pedir(QStringLiteral("estop"));
}

bool Ventana::comandoLocal(const QString & texto)
{
  // La barra es de la ventana. Se mira ANTES de mandar nada, para que un
  // /loquesea mal escrito no acabe pidiendole al brazo una orden que no existe.
  if (!texto.startsWith(QLatin1Char('/'))) {
    return false;
  }
  const QString nombre_orden = texto.mid(1).trimmed().toLower();
  if (nombre_orden == QLatin1String("clear")) {
    registro_->vaciar();
    return true;
  }
  // Los puntos de la sesion se borran desde aqui y no con un boton. Borrar es
  // raro -- se hace cuando se llenan los diez -- y un boton al lado de la lista
  // se pulsa por error justo cuando lo que se queria era elegir. La barra pide
  // escribir el numero, que es un paso deliberado.
  if (nombre_orden.startsWith(QLatin1String("clear_point_"))) {
    const QString cual = nombre_orden.mid(12);
    if (cual == QLatin1String("all")) {
      movimiento_->borrarPunto(0);
      return true;
    }
    bool vale = false;
    const int n = cual.toInt(&vale);
    if (vale) {
      movimiento_->borrarPunto(n);
      return true;
    }
  }
  registro_->anadirPropia(1, QStringLiteral("cmd_local_no"), texto, QString());
  return true;
}

void Ventana::mandarComando()
{
  const QString texto = comando_->text().trimmed();
  if (texto.isEmpty()) {
    return;
  }
  comando_->historial_.append(texto);
  while (comando_->historial_.size() > 100) {
    comando_->historial_.removeFirst();
  }
  // La caja se vacia porque el texto se fue, que es lo unico que esta ventana
  // sabe. Si se acepta se vera en el estado; si se rechaza, en el registro.
  comando_->clear();
  if (comandoLocal(texto)) {
    return;
  }
  const int corte = texto.indexOf(QLatin1Char(' '));
  const QString accion = (corte < 0) ? texto : texto.left(corte);
  const QString argumento = (corte < 0) ? QString() : texto.mid(corte + 1).trimmed();
  puente_->pedir(accion, argumento);
}

void Ventana::lanzarDesapegado(const QString & orden)
{
  // Arranca algo que va a matar a quien lo arranco: sin desapegarlo, el script
  // que viene a cerrar el sistema muere a la mitad cuando muere su padre, que
  // es lo primero que el script hace.
  QProcess::startDetached(QStringLiteral("bash"), {QStringLiteral("-lc"), orden});
}

void Ventana::reiniciarCapa()
{
  const QString cmd = puente_->ordenReiniciar();
  if (cmd.isEmpty()) {
    return;
  }
  QMessageBox aviso(this);
  aviso.setWindowTitle(T("reinicio_titulo"));
  aviso.setText(T("reinicio_texto").arg(cmd));
  aviso.setIcon(QMessageBox::Question);
  auto * si = aviso.addButton(T("boton_si"), QMessageBox::YesRole);
  aviso.addButton(T("boton_no"), QMessageBox::NoRole);
  aviso.exec();
  if (aviso.clickedButton() != si) {
    return;
  }
  lanzarDesapegado(cmd);
  // A quien hay que esperar se decide AHORA, mirando quien esta vivo, y no con
  // una lista escrita aqui: el guion del reinicio puede cambiar a quien baja, y
  // una lista copiada se queda vieja en silencio.
  empezarReinicio(nodos_->ultimos());
}

void Ventana::empezarReinicio(const LecturaNodos & antes)
{
  esperados_.clear();
  for (const auto & n : antes) {
    if (n.vivo) {
      esperados_ << n.nombre;
    }
  }
  reinicio_empezo_ = false;
  reinicio_desde_ = QDateTime::currentMSecsSinceEpoch();

  if (dlg_reinicio_ == nullptr) {
    dlg_reinicio_ = new QDialog(this);
    // No modal, por lo mismo que la burbuja de alarmas: un dialogo modal se
    // come el primer clic, y el paro tiene que seguir siendo un solo clic
    // mientras se espera.
    dlg_reinicio_->setWindowFlags(Qt::Tool | Qt::WindowTitleHint);
    dlg_reinicio_->setModal(false);
    dlg_reinicio_->resize(340, 260);
    auto * col = new QVBoxLayout(dlg_reinicio_);
    lbl_reinicio_ = new QLabel();
    lbl_reinicio_->setWordWrap(true);
    col->addWidget(lbl_reinicio_);
    lista_reinicio_ = new QLabel();
    lista_reinicio_->setFont(mono(9));
    lista_reinicio_->setTextFormat(Qt::RichText);
    lista_reinicio_->setAlignment(Qt::AlignTop);
    col->addWidget(lista_reinicio_, 1);
  }
  dlg_reinicio_->setWindowTitle(T("reinicio_curso_titulo"));
  lbl_reinicio_->setText(T("reinicio_curso_texto"));
  lista_reinicio_->setText(QString());
  dlg_reinicio_->show();
  dlg_reinicio_->raise();
  seguirReinicio(nodos_->ultimos());
}

void Ventana::seguirReinicio(const LecturaNodos & ahora)
{
  if (dlg_reinicio_ == nullptr || !dlg_reinicio_->isVisible()) {
    return;
  }
  int en_pie = 0;
  QStringList lineas;
  for (const QString & nombre : esperados_) {
    bool vivo = false;
    for (const auto & n : ahora) {
      if (n.nombre == nombre) {
        vivo = n.vivo;
        break;
      }
    }
    if (vivo) {
      ++en_pie;
    } else {
      reinicio_empezo_ = true;   // se ha visto irse a alguien
    }
    lineas << QStringLiteral("%1 <span style='color:%2'>%3</span>")
      .arg(nombre.toHtmlEscaped(),
      vivo ? QStringLiteral("#2d6a4f") : QStringLiteral("#a06000"),
      vivo ? T("reinicio_nodo_ok") : T("reinicio_nodo_espera"));
  }

  QString cabecera = T("reinicio_cuenta")
    .arg(en_pie).arg(esperados_.size());
  const qint64 llevamos = QDateTime::currentMSecsSinceEpoch() - reinicio_desde_;
  if (llevamos > 90000 && en_pie < esperados_.size()) {
    cabecera += QStringLiteral("\n") + T("reinicio_tarda");
  }
  lbl_reinicio_->setText(T("reinicio_curso_texto") + QStringLiteral("\n\n") + cabecera);
  lista_reinicio_->setText(lineas.join(QStringLiteral("<br>")));

  // Cerrar solo cuando estan TODOS y ademas se vio caer a alguno. Sin esa
  // segunda condicion la ventana se cierra en el primer latido, antes de que la
  // orden de matar llegue, y el operador ve un parpadeo en vez de una espera.
  if (reinicio_empezo_ && en_pie == esperados_.size() && !esperados_.isEmpty()) {
    registro_->anadirPropia(0, QStringLiteral("reinicio_listo"),
      QString(), QString());
    dlg_reinicio_->hide();
  }
}

void Ventana::acercaDe()
{
  // A mano y no QMessageBox::about: los botones que pone Qt salen en ingles
  // pase lo que pase, porque su catalogo es un .qm que aqui no se instala.
  QMessageBox acerca(this);
  acerca.setWindowTitle(T("acerca_titulo"));
  acerca.setTextFormat(Qt::RichText);
  acerca.setText(T("acerca_texto"));
  acerca.addButton(T("boton_cerrar"), QMessageBox::AcceptRole);
  acerca.exec();
}

// ------------------------------------------------------------------ cierre
void Ventana::arrancarVista()
{
  vista_->arrancar();
}

void Ventana::soltarRecursos()
{
  // Cuelga de `aboutToQuit` para que valga tambien cuando se sale por
  // `app.quit()`, que no pasa por closeEvent. Soltar RViz aqui y no en el
  // destructor es lo que evita que el proceso muera EN el cierre: cuando Qt
  // empieza a destruir widgets, el bucle de pintado todavia esta girando.
  vista_->soltar();
}

void Ventana::closeEvent(QCloseEvent * evento)
{
  const QString parar = puente_->ordenParar();
  if (parar.isEmpty()) {
    // La instalacion no ha dicho como se apaga. Se cierra la ventana y ya:
    // adivinar como bajar un sistema es peor que no ofrecerlo.
    soltarRecursos();
    evento->accept();
    return;
  }

  QMessageBox aviso(this);
  aviso.setWindowTitle(T("salir_titulo"));
  aviso.setIcon(QMessageBox::Question);
  QString texto = T("salir_pregunta");
  using E = barc_interfaces::msg::SystemState;
  if (hay_estado_ &&
    (ultimo_.mode == E::MODE_JOG || ultimo_.mode == E::MODE_MOVE ||
    ultimo_.mode == E::MODE_AUTO))
  {
    texto += QStringLiteral("\n\n") + T("salir_moviendo");
  }
  aviso.setText(texto);
  aviso.setInformativeText(
    QStringLiteral("%1\n\n%2").arg(T("salir_todo_que"), T("salir_solo_que")));

  // "Solo esta ventana" no necesita guion: cerrar la ventana termina este
  // proceso y nada mas. El resto del sistema no depende de ella.
  auto * b_todo = aviso.addButton(T("salir_todo"), QMessageBox::AcceptRole);
  auto * b_gui = aviso.addButton(T("salir_solo"), QMessageBox::DestructiveRole);
  auto * cancelar = aviso.addButton(T("salir_cancelar"), QMessageBox::RejectRole);
  // El foco arranca en Cancelar: la opcion habitual es cerrar todo, pero
  // habitual no quiere decir que la dispare un Enter que iba a otra cosa.
  aviso.setDefaultButton(qobject_cast<QPushButton *>(cancelar));
  aviso.exec();

  auto * pulsado = aviso.clickedButton();
  if (pulsado == b_todo) {
    soltarRecursos();
    lanzarDesapegado(parar);
    evento->accept();
  } else if (pulsado == b_gui) {
    soltarRecursos();
    evento->accept();
  } else {
    evento->ignore();
  }
}

}  // namespace barc_gui
