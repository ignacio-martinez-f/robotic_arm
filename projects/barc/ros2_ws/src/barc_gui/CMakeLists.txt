cmake_minimum_required(VERSION 3.16)
project(barc_gui)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# Qt genera codigo para las senales: sin esto, cada clase con Q_OBJECT falla al
# enlazar con un error que no menciona a Qt.
set(CMAKE_AUTOMOC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(ament_index_cpp REQUIRED)
find_package(barc_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)

# --- La biblioteca: todo menos el main, para que los tests puedan enlazarla.
# Las CABECERAS van en la lista a proposito. AUTOMOC empareja `src/x.cpp` con
# `src/x.hpp`; las nuestras viven en include/barc_gui/, otra ruta, asi que no
# las miraba y moc no generaba nada. El sintoma es un error de enlace que habla
# de vtables y de senales sin definir, y no menciona a Qt por ningun lado.
add_library(barc_gui_lib
  src/textos.cpp
  src/traductor.cpp
  src/unidades.cpp
  src/puente.cpp
  src/paneles.cpp
  src/paneles_estado.cpp
  src/pestanas.cpp
  src/vista.cpp
  src/ventana.cpp
  include/barc_gui/puente.hpp
  include/barc_gui/paneles_estado.hpp
  include/barc_gui/pestanas.hpp
  include/barc_gui/vista.hpp
  include/barc_gui/ventana.hpp
)
target_include_directories(barc_gui_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(barc_gui_lib PUBLIC
  Qt5::Widgets
  rviz_common::rviz_common
  rviz_rendering::rviz_rendering)
ament_target_dependencies(barc_gui_lib PUBLIC
  rclcpp barc_interfaces ament_index_cpp
  sensor_msgs geometry_msgs tf2 tf2_ros
  rviz_common rviz_rendering)

add_executable(barc_gui src/main.cpp)
target_link_libraries(barc_gui barc_gui_lib)

install(TARGETS barc_gui DESTINATION lib/${PROJECT_NAME})
# Los iconos son lo unico que este paquete lee en tiempo de ejecucion desde
# share/: ventana.cpp los busca con get_package_share_directory. La vista 3D no
# necesita compania -- vista.cpp la arma con createDisplay, no carga ningun
# .rviz, y por eso aqui no se instala ningun directorio de configuracion.
install(DIRECTORY icons DESTINATION share/${PROJECT_NAME} OPTIONAL)

install(TARGETS barc_gui_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_textos test/test_textos.cpp)
  target_link_libraries(test_textos barc_gui_lib)

  # Esta prueba LEE LAS FUENTES, asi que necesita saber donde estan. Se le pasa
  # el directorio en vez de copiar los ficheros: una copia se queda vieja, y una
  # prueba que mira una copia vieja pasa mientras el fallo esta en la de verdad.
  ament_add_gtest(test_claves test/test_claves.cpp)
  target_link_libraries(test_claves barc_gui_lib)
  target_compile_definitions(test_claves PRIVATE
    DIRECTORIO_FUENTE="${CMAKE_CURRENT_SOURCE_DIR}")
endif()

ament_export_include_directories(include)
ament_export_libraries(barc_gui_lib)
ament_package()
