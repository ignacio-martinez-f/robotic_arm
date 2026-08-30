#include "barc_gui/vista.hpp"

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
  arbol_->setChecked(true);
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
    tf_ = gestor_->createDisplay("rviz_default_plugins/TF", "TF", true);

    // SIN ESTO LA VISTA ES UNA FOTO. En RViz el raton lo atiende la herramienta
    // activa; sin ToolManager los eventos del panel no van a ninguna parte y la
    // camara no se mueve. Solo MoveCamera, por lo que dice la cabecera.
    auto * herramientas = gestor_->getToolManager();
    auto * mover = herramientas->addTool("rviz_default_plugins/MoveCamera");
    herramientas->setCurrentTool(mover);
    herramientas->setDefaultTool(mover);

    gestor_->getViewManager()->setCurrentViewControllerType(
      "rviz_default_plugins/Orbit");

    montada_ = true;
    mostrarArbol(arbol_->isChecked());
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
      .arg(T("lienzo_titulo"), T("lienzo_aparte")));
  }
}

}  // namespace barc_gui
