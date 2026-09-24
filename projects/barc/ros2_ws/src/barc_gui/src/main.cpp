// Arranca Qt, arranca ROS, y los mantiene separados.
//
// El executor corre en su propio hilo y Qt se queda con el principal, porque Qt
// insiste en el principal y a rclcpp le da igual. Todo lo que cruza va por el
// puente; aqui no se hace trabajo de nadie.
//
// El log de RViz va por el de ROS (E-12 de la auditoria del selector). Sin
// manejadores propios, rviz_common escribe TODO por la salida estandar, debug
// incluido: 53 lineas "[rviz_common:debug] Load pixmap ..." en cada arranque,
// que acababan en el log de los nodos. Con los manejadores hacia rcutils, bajo
// el logger "barc_gui.rviz", el debug lo filtra el nivel de ROS (INFO por
// defecto; se ve con --log-level barc_gui.rviz:=debug) y lo demas sale como
// una linea mas de ROS, con su nivel y su hora. Es lo que hace rviz2 con el
// suyo.

#include <string>
#include <thread>

#include <QApplication>
#include <QIcon>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <rviz_common/logging.hpp>

#include "barc_gui/puente.hpp"
#include "barc_gui/ventana.hpp"

namespace
{

constexpr const char * LOGGER_RVIZ = "barc_gui.rviz";

// Un manejador de rviz_common que escribe en rcutils con el nivel dado,
// conservando el fichero y la linea de RViz, no los de aqui. El nivel se
// mira aqui, como hacen las macros RCLCPP_*: sin eso, todo el debug se
// formatearia para nada.
rviz_common::LoggingHandler haciaRos(int nivel)
{
  return [nivel](const std::string & mensaje, const std::string & fichero, size_t linea) {
           if (!rcutils_logging_logger_is_enabled_for(LOGGER_RVIZ, nivel)) {
             return;
           }
           rcutils_log_location_t donde = {"", fichero.c_str(), linea};
           rcutils_log(&donde, nivel, LOGGER_RVIZ, "%s", mensaje.c_str());
         };
}

}  // namespace

int main(int argc, char ** argv)
{
  // NO se toca QT_XCB_GL_INTEGRATION. Ponerlo en "none" hacia falta mientras se
  // probaba a empotrar un servidor X anidado, y ahora seria justo lo contrario
  // de lo que conviene: la vista 3D dibuja con OpenGL a traves de Ogre, y
  // quitarle a Qt el visual de GLX la deja pintando por software.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  // Antes de montar nada de RViz: sus primeras lineas salen al crear la vista.
  // Y tambien hacia rviz_rendering, que tiene su propio juego de manejadores.
  rviz_common::set_logging_handlers(
    haciaRos(RCUTILS_LOG_SEVERITY_DEBUG), haciaRos(RCUTILS_LOG_SEVERITY_INFO),
    haciaRos(RCUTILS_LOG_SEVERITY_WARN), haciaRos(RCUTILS_LOG_SEVERITY_ERROR));
  rviz_common::install_rviz_rendering_log_handlers();

  auto * puente = new barc_gui::Puente();

  auto ventana = std::make_unique<barc_gui::Ventana>(puente);
  // Maximizada. Con la vista 3D dentro, la ventana ES el puesto de trabajo, y
  // dejarla a media pantalla obliga a agrandarla cada vez que se abre.
  ventana->showMaximized();
  // Despues del show(), nunca antes: el render de RViz necesita una ventana
  // nativa de verdad, y hasta que no se ensena no la hay.
  ventana->arrancarVista();
  // Y se vuelve a pedir maximizada UNA VEZ EL BUCLE ESTA EN MARCHA. Montar el
  // render de RViz crea una ventana nativa, y con ella el gestor de ventanas
  // recalcula la geometria y se queda con la de `resize()` -- 1180x780 en una
  // pantalla de 1920. Pedirlo otra vez en la misma linea no sirve: el gestor
  // todavia no ha contestado. Con un disparo a cero se pide cuando ya lo hizo.
  //
  // Y hay que LIMPIAR el estado antes de volver a pedirlo: Qt se guarda que ya
  // esta maximizada por la primera llamada, asi que la segunda no hace nada y
  // la ventana se queda con la geometria de `resize()`. Se comprobo mirando
  // _NET_WM_STATE de la ventana: no llevaba MAXIMIZED por ningun lado.
  auto * v = ventana.get();
  QTimer::singleShot(0, v, [v]() {
      v->setWindowState(v->windowState() & ~Qt::WindowMaximized);
      v->showMaximized();
    });

  // Se sueltan los recursos salga la ventana por donde salga: closeEvent cubre
  // la X y Archivo -> Salir, pero no `app.quit()`.
  QObject::connect(&app, &QApplication::aboutToQuit,
    [&ventana]() {ventana->soltarRecursos();});

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(puente->nodo());
  std::thread hilo([&executor]() {executor.spin();});

  const int codigo = app.exec();

  // Parar el executor ANTES de soltar el nodo: al reves, un callback en vuelo
  // toca un nodo que ya no existe y el proceso muere en el cierre, que es una
  // forma fea de terminar bien.
  executor.cancel();
  if (hilo.joinable()) {
    hilo.join();
  }
  delete puente;
  rclcpp::shutdown();
  return codigo;
}
