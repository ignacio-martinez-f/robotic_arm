// La vista 3D, dentro de la ventana y no al lado.
//
// Esta clase es la razon de que la interfaz este en C++. RViz no tiene enlaces
// de Python para `RenderPanel`, asi que desde Python habia que lanzar un RViz
// aparte y reparentar su ventana por X: funcionaba, costaba un tercio de los
// fotogramas y dejaba una ventana huerfana cuando algo salia mal. Aqui se usa
// la API de casa.
//
// MIRA, NO TOCA. La unica herramienta que se monta es MoveCamera: ni Interact
// ni metas ni marcadores interactivos. Una vista desde la que se pudiera
// arrastrar el brazo seria una segunda mano sobre la maquina, saltandose el
// modo, los permisos y el paro -- todo lo que decide si ahora mismo se puede
// mover. Se mira para entender lo que pasa; se manda por los botones.

#ifndef BARC_GUI__VISTA_HPP_
#define BARC_GUI__VISTA_HPP_

#include <memory>
#include <string>

#include <QCheckBox>
#include <QLabel>
#include <QPointer>
#include <QTimer>
#include <QWidget>

#include "barc_gui/lecturas.hpp"

namespace rviz_common
{
class Display;
class RenderPanel;
class VisualizationManager;
namespace ros_integration
{
class RosNodeAbstraction;
}
}  // namespace rviz_common

namespace barc_gui
{

class Vista : public QWidget
{
  Q_OBJECT

public:
  /// `marco_tcp` es donde se dibuja la terna de la herramienta.
  Vista(const std::string & marco_fijo, const std::string & marco_tcp,
    QWidget * padre = nullptr);
  ~Vista() override;

  /// Monta el render. Se llama DESPUES de que la ventana este en pantalla.
  /**
   * `initialize()` del render window necesita una ventana nativa de verdad, y
   * antes de `show()` todavia no la hay. Llamarlo en el constructor deja un
   * panel negro que no se recupera.
   *
   * Devuelve false si no se pudo montar. No es motivo para no abrir: la
   * interfaz sirve sin vista 3D -- se pierde el dibujo, no el control -- asi
   * que en su sitio se deja un aviso y el resto sigue funcionando.
   */
  bool arrancar();

  /// Para el render y suelta lo de RViz, en orden y antes de que Qt cierre.
  void soltar();

  void retraducir();

public slots:
  /// El puerto publicado. Sin CONECTADO no hay modelo que dibujar, y se dice.
  void alRecibirPuerto(barc_gui::EstadoPuerto puerto);

signals:
  /// Fotogramas por segundo, una vez por segundo. Salen del contador de
  /// cuadros de RViz, no de una estimacion: es el numero de verdad.
  void fpsCambio(double fps);

protected:
  void resizeEvent(QResizeEvent * evento) override;

private:
  void mostrarArbol(bool visible);
  void mostrarEjes(bool visible);
  void medirFps();
  void camaraIsometrica();
  void colocarSinModelo();

  QCheckBox * arbol_ {nullptr};
  QCheckBox * ejes_ {nullptr};
  QLabel * aviso_ {nullptr};
  /// El rotulo "sin modelo" sobre el render, mientras no haya puerto
  /// conectado (D15.6). Un visor con la rejilla y nada mas parece roto.
  /// QPointer: al montar pasa a colgar de la ventana principal, que decide
  /// cuando se destruye.
  QPointer<QLabel> sin_modelo_;
  bool conectado_ {false};
  std::string marco_fijo_;
  std::string marco_tcp_;

  std::shared_ptr<rviz_common::ros_integration::RosNodeAbstraction> nodo_;
  rviz_common::RenderPanel * panel_ {nullptr};
  rviz_common::VisualizationManager * gestor_ {nullptr};
  rviz_common::Display * tf_ {nullptr};
  rviz_common::Display * ejes_display_ {nullptr};
  bool montada_ {false};

  QTimer * reloj_fps_ {nullptr};
  uint64_t cuadros_ {0};
  qint64 medido_en_ {0};
};

}  // namespace barc_gui

#endif  // BARC_GUI__VISTA_HPP_
