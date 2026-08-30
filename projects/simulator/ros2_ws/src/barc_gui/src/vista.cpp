#include "barc_gui/vista.hpp"

#include <QDateTime>
#include <QVBoxLayout>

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

Vista::Vista(const std::string & marco_fijo, QWidget * padre)
: QWidget(padre), marco_fijo_(marco_fijo)
{
  auto * col = new QVBoxLayout(this);
  col->setContentsMargins(0, 0, 0, 0);
  col->setSpacing(0);

  // Una tira fina y nada mas. La vista es para mirar el brazo, y cada control
  // que se le pone encima es sitio que deja de ser brazo.
  arbol_ = new QCheckBox();
  // Apagado al abrir. Con seis juntas el arbol tapa el modelo, y lo que se
  // quiere ver nada mas abrir es el brazo: el arbol sirve para entender por que
  // esta donde esta, que es una pregunta que se hace despues.
  arbol_->setChecked(false);
  arbol_->setStyleSheet(QStringLiteral(
      "QCheckBox { color: #bbb; background: #2b2b2b; padding: 3px 6px; }"));
  connect(arbol_, &QCheckBox::toggled, this, &Vista::mostrarArbol);
  col->addWidget(arbol_);

  aviso_ = new QLabel();
  aviso_->setAlignment(Qt::AlignCenter);
  aviso_->setStyleSheet(QStringLiteral("color: #777; background: #2b2b2b;"));
  col->addWidget(aviso_, 1);

  retraducir();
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
    auto * robot = gestor_->createDisplay(
      "rviz_default_plugins/RobotModel", "Robot", true);
    if (robot) {
      robot->subProp("Description Topic")->setValue("/robot_description");
    }
    tf_ = gestor_->createDisplay(
      "rviz_default_plugins/TF", "TF", arbol_->isChecked());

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

    // Se mide una vez por segundo. Mas a menudo daria un numero que baila y no
    // se puede leer; menos, uno que llega tarde para notar un tiron.
    cuadros_ = gestor_->getFrameCount();
    medido_en_ = QDateTime::currentMSecsSinceEpoch();
    reloj_fps_ = new QTimer(this);
    connect(reloj_fps_, &QTimer::timeout, this, &Vista::medirFps);
    reloj_fps_->start(1000);
    return true;
  } catch (const std::exception & e) {
    // Se pierde el dibujo, no el control: la interfaz sirve igual sin vista 3D,
    // asi que se deja dicho que falta y el resto sigue funcionando.
    aviso_->setText(QStringLiteral("%1\n\n%2")
      .arg(T("vista_no_va"), QString::fromUtf8(e.what())));
    aviso_->show();
    arbol_->setEnabled(false);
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
  tf_ = nullptr;
  nodo_.reset();
}

void Vista::retraducir()
{
  arbol_->setText(T("vista_arbol"));
  if (!montada_) {
    aviso_->setText(QStringLiteral("%1\n\n%2")
      .arg(T("lienzo_titulo"), T("vista_montando")));
  }
}

}  // namespace barc_gui
