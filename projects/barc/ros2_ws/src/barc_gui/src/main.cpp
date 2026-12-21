// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The operator window of the BARC arm: a Qt window plus a ROS 2 node (the
// Bridge, named barc_gui), in one process. This file is the program's main
// file: it starts both and keeps them apart.
//
// WHAT THE PROGRAM IS
//   The window shows what the system reports (modes, alarms, positions, the
//   event log, a 3D view of the arm) and sends the operator's requests to
//   input_router. It draws nothing on its own account: every widget is filled
//   from a topic. The Bridge is the only place where Qt and ROS touch: Qt keeps
//   the main thread, the Bridge's node is spun by an executor on a thread of
//   its own, and what crosses goes through Qt's queued signals and the
//   bridge's requests.
//
// WHAT main DOES, IN ORDER
//   1. Creates the QApplication and initialises rclcpp.
//   2. Routes RViz's log into ROS's, before anything of RViz is built.
//   3. Creates the Bridge (the node, its subscriptions and clients).
//   4. Creates the Window around the Bridge, shows it maximized, then mounts
//      the 3D view (it needs the native window that show() creates) and asks
//      for maximized again once the event loop runs.
//   5. Hooks releaseResources() to aboutToQuit, so RViz is released whichever
//      way the program ends.
//   6. Spins the Bridge's node on an executor in a thread of its own.
//   7. Runs Qt's event loop until the window closes.
//   8. Stops the executor, joins its thread, deletes the Bridge, shuts rclcpp
//      down and returns Qt's exit code.
//
// WHERE THINGS ARE (src/ and include/barc_gui/; a .hpp and its .cpp are one line)
//   ROS side
//     bridge.hpp, bridge.cpp                the Bridge: parameters, subscriptions, service
//                                           clients, timers (the wiring)
//     bridge_readings.cpp                   raw messages digested into readings.hpp's structs
//     bridge_port.cpp                       the link phase (/link_state) and the worlds folder
//     bridge_requests.cpp                   /system_state, /ui/event_log, requests through the door,
//                                           the driver and zero orders, routine loads
//     bridge_teach.cpp                      locating a taught point
//     bridge_translation.cpp                the cache of texts translated by barc_translator
//     readings.hpp                          the plain data the Bridge hands to the widgets
//   The window
//     window.hpp, window.cpp                Window: constructor (wiring), menus, closing
//     window_layout.cpp                     the columns and the Status tab's layout
//     window_updates.cpp                    the slots fed by the Bridge (state, events, port, alarms,
//                                           joints, TCP, nodes)
//     window_language.cpp                   language change, estop button, status bar
//     window_commands.cpp                   the command box: local `/` commands, sending, /help
//     window_restart.cpp                    the restart window of a layer
//     window_help.cpp                       About, shortcuts, pad map, opening paths and URLs
//     window_teach.cpp                      the teach mini box and its question
//   Status tab (one panel per file; the pure decisions are apart)
//     status_logic.hpp, status_logic.cpp    what the drives strip, toggles and "Set zero" may do
//     status_look.hpp, status_look.cpp      the status colours, severity, HTML escaping
//     mode_panel.hpp, mode_panel.cpp        the mode banner
//     position_panel.hpp, .cpp              where the tip is, in one line
//     joints_panel.hpp, .cpp                each joint and its encoder
//     drivers_panel.hpp, .cpp               one toggle per driver
//     control_mode_panel.hpp, .cpp          each joint's control mode
//     nodes_panel.hpp, .cpp                 who is alive
//     alarms_panel.hpp, .cpp                the alarm counter
//     alarm_dialog.hpp, .cpp                the alarm bubble
//     link_panel.hpp, link_panel.cpp,
//       link_panel_draw.cpp                 port selector, link phase, drives strip, readiness
//     link_port.hpp, link_port.cpp          the table of what is specific to each port
//   Permanent block
//     log_panel.hpp, log_panel.cpp          the event log
//     command_line.hpp, command_line.cpp   the command box with history and a search list
//     commands.hpp, commands.cpp            the command catalogue (commands.yaml of barc_input_router)
//   Motion tab
//     motion_tab.hpp, motion_tab.cpp        constructor, refresh, TCP and joints readings
//     motion_tab_jog.cpp                    the jog pad, rotations, joints, steps
//     motion_tab_goals.cpp                  goals, saved points, paths
//     coordinates_panel.hpp, .cpp           the tip's coordinates and their system
//   Routines tab
//     routines_tab.hpp, routines_tab.cpp    constructor, scale, input, Teach page switch
//     routines_tab_list.cpp                 the library and a routine's steps
//     routines_tab_run.cpp                  the run panel and its buttons
//     routine_table.hpp, routine_table.cpp  the table of the tab
//   Teach (a page of the Routines tab and a mini box over the 3D view)
//     teach_tab.hpp, teach_tab.cpp,
//       teach_tab_steps.cpp                 the Teach page and its step table
//     teach_mini.hpp, teach_mini.cpp        the small box over the 3D view
//     teach_ask.hpp, teach_ask.cpp          the questions both ask before a request goes out
//     teach_cells.hpp, teach_cells.cpp      table cells and speed limits the two halves share
//   Tool tab
//     tool_tab.hpp, tool_tab.cpp            constructor, refresh, tool texts
//     tool_tab_build.cpp                    channels and actions widgets
//     tool_tab_library.cpp                  the library of sheets
//     tool_tab_orders.cpp                   rules and orders: mount, remove, set channel, save
//   Pad map (Help > Pad map)
//     pad_map.hpp, pad_map.cpp              the box over the 3D view, fed from the pad
//     pad_canvas.hpp, pad_canvas.cpp        the pad drawn and labelled
//     pad_drawing.hpp                       the canvas size and the drawing's constants
//   3D view
//     view.hpp, view.cpp                    the embedded RViz render
//     spinner.hpp, spinner.cpp              the spinning wheel on the view's label
//   Texts and units
//     texts.hpp, texts.cpp, translator.cpp  the table of texts, the Translator, check()
//     units.hpp, units.cpp                  the angle unit (degrees or radians)
//     number_text.hpp, number_text.cpp      numbers and vectors as text
//   Small shared widgets and helpers
//     clickable.hpp, clickable.cpp          a label that can be pressed
//     no_wheel_combo.hpp, no_wheel_combo.cpp  a combo box that leaves the wheel to the scroll area
//     clamped_label.hpp                     a label of a few lines cut with an ellipsis
//     wrapped_tip.hpp, wrapped_tip.cpp      a tooltip that wraps
//     separators.hpp, separators.cpp        thin rules between groups
//     fonts.hpp, fonts.cpp                  the monospaced face of the numbers
//     colors.hpp                            the colours of the three axes
//   Tests are in test/.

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
  // window keeps the geometry from `resize()` (its _NET_WM_STATE has no
  // MAXIMIZED).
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
