#include "barc_gui/vista.hpp"

#include <QDateTime>
#include <QHBoxLayout>
#include <QResizeEvent>
#include <QVBoxLayout>
#include <QWindow>

#include <rviz_common/display.hpp>
#include <rviz_common/properties/property.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/tool_manager.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <rviz_rendering/render_window.hpp>

#include "barc_gui/textos.hpp"

namespace barc_gui
{

Vista::Vista(const std::string & marco_fijo, const std::string & marco_tcp,
  QWidget * padre)
: QWidget(padre), marco_fijo_(marco_fijo), marco_tcp_(marco_tcp)
{
  auto * col = new QVBoxLayout(this);
  col->setContentsMargins(0, 0, 0, 0);
  col->setSpacing(0);

  // Una tira fina y nada mas. La vista es para mirar el brazo, y cada control
  // que se le pone encima es sitio que deja de ser brazo.
  auto * tira = new QWidget();
  tira->setStyleSheet(QStringLiteral("background: #2b2b2b;"));
  auto * fila = new QHBoxLayout(tira);
  fila->setContentsMargins(6, 3, 6, 3);
  fila->setSpacing(14);

  // Apagado al abrir. Con seis juntas el arbol tapa el modelo, y lo que se
  // quiere ver nada mas abrir es el brazo: el arbol sirve para entender por que
  // esta donde esta, que es una pregunta que se hace despues.
  arbol_ = new QCheckBox();
  arbol_->setChecked(false);
  arbol_->setStyleSheet(QStringLiteral("QCheckBox { color: #bbb; }"));
  connect(arbol_, &QCheckBox::toggled, this, &Vista::mostrarArbol);
  fila->addWidget(arbol_);

  // Solo la terna de la herramienta, sin el arbol entero. Es lo que contesta
  // "hacia donde va el brazo si pulso +X", y para eso el arbol completo sobra:
  // con seis juntas hay siete ternas y la que importa es una.
  ejes_ = new QCheckBox();
  // Apagada al abrir, como el arbol: la vista se abre para mirar el brazo, y
  // la terna se enciende cuando hay que decidir hacia donde va un jog.
  ejes_->setChecked(false);
  ejes_->setStyleSheet(QStringLiteral("QCheckBox { color: #bbb; }"));
  connect(ejes_, &QCheckBox::toggled, this, &Vista::mostrarEjes);
  fila->addWidget(ejes_);

  fila->addStretch(1);
  col->addWidget(tira);

  aviso_ = new QLabel();
  aviso_->setAlignment(Qt::AlignCenter);
  aviso_->setStyleSheet(QStringLiteral("color: #777; background: #2b2b2b;"));
  col->addWidget(aviso_, 1);

  // Sin puerto conectado no llega /robot_description y RViz pinta la rejilla
  // sola: un visor sin brazo y sin explicacion parece roto (D15.6). El rotulo
  // va ENCIMA del render, no en su lugar: la rejilla sigue diciendo que la
  // vista funciona, y el rotulo dice por que no hay nada que ver.
  //
  // Nace aqui, pero se cuelga de la ventana principal al montar el render
  // (arrancar). El render de RViz es un QWindow empotrado, y Qt cuelga
  // su ventana X directamente de la ventana principal, por ENCIMA de todo el
  // arbol de widgets: un rotulo hijo de esta vista quedaria debajo del render
  // por mucho que se le subiese (medido con xwininfo, 2026-09-23). Hijo
  // nativo de la ventana principal y subido, es hermano del render en X y
  // queda encima.
  sin_modelo_ = new QLabel(this);
  sin_modelo_->setAlignment(Qt::AlignCenter);
  sin_modelo_->setStyleSheet(QStringLiteral(
      "color: #ddd; background: #3c3c3c; border: 1px solid #5a5a5a; padding: 8px 14px;"));
  sin_modelo_->hide();

  retraducir();
}

void Vista::alRecibirPuerto(barc_gui::EstadoPuerto puerto)
{
  fase_ = puerto.fase;
  // El modelo solo en CONNECTED (D16.5). Fuera de ahi se quedaba pintado en
  // la ultima pose que tuvo, bajo un rotulo que decia que no habia modelo. Al
  // volver a CONNECTED la sesion ya es nueva y el resetTime() ya se hizo: la
  // senal de sesion llega antes que esta, por la misma cola.
  if (robot_) {
    robot_->setEnabled(fase_ == EstadoPuerto::CONECTADO);
  }
  if (sin_modelo_) {
    sin_modelo_->setText(textoSinModelo());
  }
  colocarSinModelo();
}

void Vista::alEmpezarSesion()
{
  // Vacia el buffer de TF de RViz y reinicia los displays. Sin esto el modelo
  // vuelve en la pose de la sesion anterior hasta que el reloj nuevo alcanza
  // al viejo (E-03). No toca la camara ni los interruptores: eso es de quien
  // mira, no del puerto.
  if (gestor_) {
    gestor_->resetTime();
  }
}

QString Vista::textoSinModelo() const
{
  switch (fase_) {
    case EstadoPuerto::CONECTADO:
      return QString();
    case EstadoPuerto::CONECTANDO:
      return T("vista_conectando");
    case EstadoPuerto::ENLACE_PERDIDO:
      return T("vista_sin_enlace");
    case EstadoPuerto::CERRANDO:
      return T("vista_cerrando");
    case EstadoPuerto::FALLIDO:
      return T("vista_sin_respuesta");
    default:
      return T("vista_sin_modelo");
  }
}

void Vista::resizeEvent(QResizeEvent * evento)
{
  QWidget::resizeEvent(evento);
  colocarSinModelo();
}

void Vista::colocarSinModelo()
{
  // Solo con el render montado: antes, o si no se pudo montar, el hueco ya
  // lo ocupa el aviso, que dice otra cosa.
  if (sin_modelo_ == nullptr) {
    return;
  }
  if (!montada_ || panel_ == nullptr || fase_ == EstadoPuerto::CONECTADO) {
    sin_modelo_->hide();
    return;
  }
  QWidget * principal = window();
  sin_modelo_->adjustSize();
  const QRect zona(panel_->mapTo(principal, QPoint(0, 0)), panel_->size());
  sin_modelo_->move(zona.center() - sin_modelo_->rect().center());
  sin_modelo_->show();
  // Se sube su ventana X, no el widget: QWidget::raise() no hace nada si el
  // widget ya es el ultimo de sus hermanos en Qt, y el render no es un
  // hermano que Qt cuente (es un QWindow). Solo el apilado de X lo pone
  // encima; comprobado con xwininfo.
  if (QWindow * ventana = sin_modelo_->windowHandle()) {
    ventana->raise();
  }
}

Vista::~Vista()
{
  soltar();
}

bool Vista::arrancar()
{
  if (montada_) {
    return true;
  }
  try {
    // Un nodo propio, y no el de la interfaz. RViz lo quiere envuelto en su
    // RosNodeAbstraction, que se construye su nodo y lo gira en su propio hilo;
    // no admite uno ya hecho. Aparece como /barc_gui_vista en la lista de
    // nodos, y el nombre dice de quien es para que nadie lo confunda con un
    // segundo cliente del brazo: no manda nada, solo se suscribe.
    nodo_ = std::make_shared<rviz_common::ros_integration::RosNodeAbstraction>(
      "barc_gui_vista");

    // El rotulo "sin modelo" pasa a colgar de la ventana principal, nativo, y
    // ANTES de crear el render: hacerlo despues obliga a Qt a rehacer las
    // ventanas X hermanas y el render acaba debajo de ellas, tapado (se vio).
    sin_modelo_->setParent(window());
    sin_modelo_->setAttribute(Qt::WA_NativeWindow);
    sin_modelo_->hide();

    panel_ = new rviz_common::RenderPanel(this);
    layout()->replaceWidget(aviso_, panel_);
    aviso_->hide();
    panel_->show();

    // El render window necesita la ventana nativa ya creada. Por eso esto no
    // esta en el constructor: antes del show() de la ventana principal todavia
    // no la hay, y lo que queda es un panel negro que no se recupera.
    panel_->getRenderWindow()->initialize();

    gestor_ = new rviz_common::VisualizationManager(
      panel_, nodo_, nullptr, nodo_->get_raw_node()->get_clock());
    panel_->initialize(gestor_);
    gestor_->initialize();
    gestor_->startUpdate();
    gestor_->setFixedFrame(QString::fromStdString(marco_fijo_));

    gestor_->createDisplay("rviz_default_plugins/Grid", "Grid", true);
    // Encendido solo si ya se esta en CONNECTED: la vista puede montarse con
    // el puerto ya abierto o sin ninguno (D16.5).
    robot_ = gestor_->createDisplay(
      "rviz_default_plugins/RobotModel", "Robot",
      fase_ == EstadoPuerto::CONECTADO);
    if (robot_) {
      robot_->subProp("Description Topic")->setValue("/robot_description");
    }
    tf_ = gestor_->createDisplay(
      "rviz_default_plugins/TF", "TF", arbol_->isChecked());

    // La terna de la herramienta, sola. Un display Axes anclado al marco del
    // TCP dibuja exactamente los tres ejes con sus colores, que es lo que hay
    // que ver antes de pulsar un boton de jog. Sale gratis: RViz ya lo trae.
    ejes_display_ = gestor_->createDisplay(
      "rviz_default_plugins/Axes", "TCP", ejes_->isChecked());
    if (ejes_display_) {
      if (auto * marco = ejes_display_->subProp("Reference Frame")) {
        marco->setValue(QString::fromStdString(marco_tcp_));
      }
      // Cortos y finos: son una referencia de direccion, no una pieza mas de
      // la escena. Largos taparian la herramienta que se quiere mirar.
      if (auto * largo = ejes_display_->subProp("Length")) {
        largo->setValue(0.12);
      }
      if (auto * radio = ejes_display_->subProp("Radius")) {
        radio->setValue(0.006);
      }
    }

    // SIN ESTO LA VISTA ES UNA FOTO. En RViz el raton lo atiende la herramienta
    // activa; sin ToolManager los eventos del panel no van a ninguna parte y la
    // camara no se mueve. Solo MoveCamera, por lo que dice la cabecera.
    auto * herramientas = gestor_->getToolManager();
    auto * mover = herramientas->addTool("rviz_default_plugins/MoveCamera");
    herramientas->setCurrentTool(mover);
    herramientas->setDefaultTool(mover);

    gestor_->getViewManager()->setCurrentViewControllerType(
      "rviz_default_plugins/Orbit");
    camaraIsometrica();

    montada_ = true;
    mostrarArbol(arbol_->isChecked());
    mostrarEjes(ejes_->isChecked());

    // Se mide una vez por segundo. Mas a menudo daria un numero que baila y no
    // se puede leer; menos, uno que llega tarde para notar un tiron.
    cuadros_ = gestor_->getFrameCount();
    medido_en_ = QDateTime::currentMSecsSinceEpoch();
    reloj_fps_ = new QTimer(this);
    connect(reloj_fps_, &QTimer::timeout, this, &Vista::medirFps);
    reloj_fps_->start(1000);
    colocarSinModelo();
    // El render termina de montarse con el bucle de eventos en marcha: se
    // vuelve a colocar el rotulo un segundo despues, ya con todo en su sitio.
    QTimer::singleShot(1000, this, &Vista::colocarSinModelo);
    return true;
  } catch (const std::exception & e) {
    // Se pierde el dibujo, no el control: la interfaz sirve igual sin vista 3D,
    // asi que se deja dicho que falta y el resto sigue funcionando.
    aviso_->setText(QStringLiteral("%1\n\n%2")
      .arg(T("vista_no_va"), QString::fromUtf8(e.what())));
    aviso_->show();
    arbol_->setEnabled(false);
    ejes_->setEnabled(false);
    return false;
  }
}

void Vista::camaraIsometrica()
{
  // El brazo de frente y en horizontal se ve plano: los eslabones se solapan y
  // no se sabe cual esta delante. Desde una esquina y algo elevado se aprecia
  // el volumen, que es para lo que sirve una vista 3D.
  //
  // Los angulos van en radianes. 45 grados de guinada y 35 de cabeceo son la
  // isometrica de manual; el foco se sube 0,4 m para centrar el brazo en vez de
  // su base.
  auto * camara = gestor_->getViewManager()->getCurrent();
  if (!camara) {
    return;
  }
  auto poner = [camara](const char * nombre, double valor) {
      if (auto * p = camara->subProp(nombre)) {
        p->setValue(valor);
      }
    };
  poner("Yaw", 0.785);
  poner("Pitch", 0.615);
  poner("Distance", 2.2);
  // El foco es un vector, y sus componentes son propiedades hijas: ponerle una
  // cadena "0;0;0.4" depende de como la parsee RViz, y esto no depende de nada.
  if (auto * foco = camara->subProp("Focal Point")) {
    if (auto * z = foco->subProp("Z")) {
      z->setValue(0.4);
    }
  }
}

void Vista::medirFps()
{
  if (!gestor_) {
    return;
  }
  const uint64_t ahora_cuadros = gestor_->getFrameCount();
  const qint64 ahora_ms = QDateTime::currentMSecsSinceEpoch();
  const qint64 pasado = ahora_ms - medido_en_;
  if (pasado <= 0) {
    return;
  }
  emit fpsCambio((ahora_cuadros - cuadros_) * 1000.0 / pasado);
  cuadros_ = ahora_cuadros;
  medido_en_ = ahora_ms;
}

void Vista::mostrarEjes(bool visible)
{
  if (ejes_display_) {
    ejes_display_->setEnabled(visible);
  }
}

void Vista::mostrarArbol(bool visible)
{
  // El arbol de TF es util para entender por que el brazo esta donde esta, y
  // estorba para mirar el brazo: con seis juntas tapa el modelo. Por eso se
  // apaga y se enciende en vez de elegirse una vez.
  if (tf_) {
    tf_->setEnabled(visible);
  }
}

void Vista::soltar()
{
  if (!montada_) {
    return;
  }
  montada_ = false;
  if (sin_modelo_) {
    sin_modelo_->hide();
  }
  // El reloj primero: si sigue disparando mientras se destruye el gestor, mide
  // cuadros de algo que ya no existe.
  if (reloj_fps_) {
    reloj_fps_->stop();
  }
  // El orden importa y no es negociable: primero se para el bucle de pintado,
  // porque un frame a medio dibujar sobre un gestor ya destruido se lleva el
  // proceso por delante en el cierre -- que es una forma fea de terminar bien.
  if (gestor_) {
    gestor_->stopUpdate();
    delete gestor_;
    gestor_ = nullptr;
  }
  robot_ = nullptr;
  tf_ = nullptr;
  ejes_display_ = nullptr;
  nodo_.reset();
}

void Vista::retraducir()
{
  arbol_->setText(T("vista_arbol"));
  ejes_->setText(T("vista_ejes"));
  ejes_->setToolTip(T("vista_ejes_ayuda"));
  sin_modelo_->setText(textoSinModelo());
  colocarSinModelo();
  if (!montada_) {
    aviso_->setText(QStringLiteral("%1\n\n%2")
      .arg(T("lienzo_titulo"), T("vista_montando")));
  }
}

}  // namespace barc_gui
