// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include <string>
#include <thread>

#include <QApplication>
#include <QIcon>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <rviz_common/logging.hpp>

#include "barc_gui/bridge.hpp"
#include "barc_gui/window.hpp"

// RViz's log goes through ROS's. Without handlers of its own, rviz_common
// writes EVERYTHING to standard output, debug included: 53 lines of
// "[rviz_common:debug] Load pixmap ..." on every start, which end up in the
// nodes' log. With the handlers pointed at rcutils, under the logger
// "barc_gui.rviz", debug is filtered by the ROS level (INFO by default; shown
// with --log-level barc_gui.rviz:=debug) and the rest comes out as one more
// ROS line, with its level and its time. It is what rviz2 does with its own.

namespace
{

constexpr const char * LOGGER_RVIZ = "barc_gui.rviz";

// An rviz_common handler that writes to rcutils at the given level, keeping
// RViz's file and line, not the ones here. The level is checked here, as the
// RCLCPP_* macros do: without that, all the debug would be formatted for
// nothing.
rviz_common::LoggingHandler toRos(int level)
{
  return [level](const std::string & message, const std::string & file, size_t line) {
           if (!rcutils_logging_logger_is_enabled_for(LOGGER_RVIZ, level)) {
             return;
           }
           rcutils_log_location_t where = {"", file.c_str(), line};
           rcutils_log(&where, level, LOGGER_RVIZ, "%s", message.c_str());
         };
}

}  // namespace

// Starts Qt, starts ROS, and keeps them apart.
//
// The executor runs in its own thread and Qt keeps the main one, because Qt
// insists on the main thread and rclcpp does not care. Everything that crosses
// goes through the bridge; no work of anybody else's is done here.
int main(int argc, char ** argv)
{
  // QT_XCB_GL_INTEGRATION is left alone. Setting it to "none" would take the
  // GLX visual away from Qt, and the 3D view draws with OpenGL through Ogre:
  // without GLX it falls back to software rendering.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  // Before anything of RViz is built: its first lines come out when the view
  // is created. And also towards rviz_rendering, which has its own set of
  // handlers.
  rviz_common::set_logging_handlers(
    toRos(RCUTILS_LOG_SEVERITY_DEBUG), toRos(RCUTILS_LOG_SEVERITY_INFO),
    toRos(RCUTILS_LOG_SEVERITY_WARN), toRos(RCUTILS_LOG_SEVERITY_ERROR));
  rviz_common::install_rviz_rendering_log_handlers();

  auto * bridge = new barc_gui::Bridge();

  auto win = std::make_unique<barc_gui::Window>(bridge);
  // Maximized. With the 3D view inside, the window IS the workstation, and
  // leaving it at half the screen means enlarging it every time it opens.
  win->showMaximized();
  // After show(), never before: the RViz render needs a real native window,
  // and until the window is shown there is none.
  win->startView();
  // And maximized is asked for again ONCE THE EVENT LOOP IS RUNNING. Building
  // the RViz render creates a native window, and with it the window manager
  // recomputes the geometry and keeps the one from `resize()` -- 1180x780 on a
  // 1920 screen. Asking again on the next line does not help: the window
  // manager has not answered yet. A zero-delay shot asks once it has.
  //
  // And the state has to be CLEARED before asking again: Qt remembers it is
  // already maximized from the first call, so the second does nothing and the
  // window keeps the geometry from `resize()`. Checked by reading the window's
  // _NET_WM_STATE: it carried no MAXIMIZED at all.
  auto * v = win.get();
  QTimer::singleShot(0, v, [v]() {
      v->setWindowState(v->windowState() & ~Qt::WindowMaximized);
      v->showMaximized();
    });

  // Resources are released whichever way the window goes: closeEvent covers
  // the X and File -> Quit, but not `app.quit()`.
  QObject::connect(&app, &QApplication::aboutToQuit,
    [&win]() {win->releaseResources();});

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge->node());
  std::thread spin_thread([&executor]() {executor.spin();});

  const int code = app.exec();

  // Stop the executor BEFORE releasing the node: the other way round, a
  // callback in flight touches a destroyed node and the process dies on
  // shutdown, which is an ugly way to finish well.
  executor.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  delete bridge;
  rclcpp::shutdown();
  return code;
}
