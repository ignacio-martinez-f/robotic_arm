// Lo que la ventana necesita saber, ya masticado.
//
// El puente no manda mensajes de ROS crudos a los paneles: manda ESTO. Un
// panel que recibiese un JointState tendria que saber que las posiciones vienen
// en radianes, que `name` y `position` pueden traer distinta longitud, y que
// hay que cruzarlo con /arm_fault para saber si alguna junta esta mal. Eso es
// trabajo del puente; lo que llega al panel ya esta en grados y emparejado.
//
// Van por senal entre hilos, asi que estan registradas como metatipos en el
// constructor del puente. Sin registrar, Qt descarta la llamada con un aviso y
// el panel se queda quieto sin que nada explote.

#ifndef BARC_GUI__LECTURAS_HPP_
#define BARC_GUI__LECTURAS_HPP_

#include <QMetaType>
#include <QString>
#include <QVector>

namespace barc_gui
{

/// Una junta: donde esta y que dijo el brazo de su encoder.
struct LecturaJunta
{
  QString nombre;
  double grados {0.0};
  /// Lo que el brazo reporto de ESTA junta. `false` no es "buena": es "nadie
  /// ha dicho nada de ella", que es lo unico que se sabe.
  bool hay_fallo {false};
  uint8_t fallo {0};
};

/// Un nodo del sistema y su ultimo latido.
struct LecturaNodo
{
  QString nombre;
  uint8_t estado {0};
  QString detalle;
  /// Uno que ya latio y dejo de hacerlo se queda en la lista marcado como
  /// ausente: quitarlo lo haria desaparecer justo cuando empieza a importar.
  bool vivo {false};
};

/// Donde esta la punta, leido de TF.
struct LecturaTcp
{
  /// Falsa mientras el buffer de TF se llena, y falsa tambien si nadie publica
  /// TF. Ninguna de las dos es un fallo que reportar: la pantalla ensena
  /// guiones y ya se ve.
  bool valida {false};
  QString referencia;
  double x {0.0}, y {0.0}, z {0.0};        // mm
  double rx {0.0}, ry {0.0}, rz {0.0};     // grados
};

using LecturaJuntas = QVector<LecturaJunta>;
using LecturaNodos = QVector<LecturaNodo>;

}  // namespace barc_gui

Q_DECLARE_METATYPE(barc_gui::LecturaJuntas)
Q_DECLARE_METATYPE(barc_gui::LecturaNodos)
Q_DECLARE_METATYPE(barc_gui::LecturaTcp)

#endif  // BARC_GUI__LECTURAS_HPP_
