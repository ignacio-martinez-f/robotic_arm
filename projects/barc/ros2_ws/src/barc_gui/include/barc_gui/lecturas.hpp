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

#include <cstdint>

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

/// Una entrada de la segunda fila del panel de enlace: un mundo, un puerto
/// serie, un brazo en la red. Es un LinkOption ya pasado a Qt: lo que
/// link_manager encontro en esta maquina. Se elige, no se escribe, y lo que
/// vuelve en `connect` es `valor`, nunca `texto`.
struct OpcionPuerto
{
  QString valor;          // lo que viaja en connect
  QString texto;          // lo que se lee
  bool disponible {true};
  QString motivo;         // por que no, si no
  int senal_dbm {0};      // la senal que ve el dispositivo (WiFi); 0 = no se sabe
};

/// El puerto y su fase, tal como link_manager los publica en /link_state.
/**
 * La pantalla no decide nada de esto: lo pinta. Los enum llevan los mismos
 * nombres y valores que LinkState (PORT_* y PHASE_*), para que la conversion
 * sea copiar y no traducir.
 *
 * Lo que va por puerto (disponible, motivo, opciones, por_defecto, ayuda) se
 * indexa como LinkState.ports: posicion = puerto - 1, es decir 0 SIM, 1 USB,
 * 2 WIFI. Los tres estan siempre, disponibles o no, para poder ensenar en
 * gris los que no lo estan, con su motivo.
 */
struct EstadoPuerto
{
  enum Puerto : uint8_t {NINGUNO = 0, SIM = 1, USB = 2, WIFI = 3};
  enum Fase : uint8_t
  {
    SIN_PUERTO = 0, CONECTANDO = 1, CONECTADO = 2, ENLACE_PERDIDO = 3,
    CERRANDO = 4, FALLIDO = 5
  };
  static constexpr int kPuertos = 3;
  /// La posicion de un puerto en los arrays de abajo, o -1 si no es ninguno.
  static int indice(uint8_t p) {return (p >= SIM && p <= WIFI) ? p - 1 : -1;}

  uint8_t puerto {NINGUNO};
  uint8_t fase {SIN_PUERTO};
  uint8_t intento {0};
  /// La M de "intento N de M": LinkState.max_attempts, el parametro de
  /// link_manager tal cual (E-28). Antes era un 3 escrito aqui, que mentia el
  /// dia que alguien cambiase el parametro.
  uint8_t max_intentos {0};
  QString detalle;
  /// Que puede ofrecer ESTA maquina por cada puerto, y por que no.
  bool disponible[kPuertos] {false, false, false};
  QString motivo[kPuertos];
  /// D14: el segundo nivel. Por puerto, las opciones que hay, como se llama la
  /// de por defecto, y una linea de ayuda ya redactada.
  QVector<OpcionPuerto> opciones[kPuertos];
  QString por_defecto[kPuertos];
  QString ayuda[kPuertos];
  /// La carpeta de mundos del simulador (LinkState.ports[0].folder), que el
  /// boton Carpeta... abre en el explorador sin pasar por la puerta.
  QString carpeta;
  /// La opcion con la que se abrio el puerto puesto, YA RESUELTA por
  /// link_manager (E-28): abierto con la de por defecto, trae su nombre
  /// ("arm_world.sdf"), no un vacio. Vacia solo sin puerto, o con una pila
  /// adoptada al nacer, cuya opcion nadie le dijo a link_manager.
  QString opcion_activa;
};

}  // namespace barc_gui

Q_DECLARE_METATYPE(barc_gui::LecturaJuntas)
Q_DECLARE_METATYPE(barc_gui::LecturaNodos)
Q_DECLARE_METATYPE(barc_gui::LecturaTcp)
Q_DECLARE_METATYPE(barc_gui::EstadoPuerto)

#endif  // BARC_GUI__LECTURAS_HPP_
