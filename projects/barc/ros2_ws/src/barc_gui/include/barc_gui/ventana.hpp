// La ventana: lo que el operador ve, y solo lo que el sistema reporto.
//
// Con la distribucion de bCNC, que es la interfaz en la que este proyecto
// piensa: una columna con el ribbon de contextos arriba y, bajo una raya, el
// bloque permanente -- paro, registro, linea de comando -- que no cambia al
// cambiar de pestana ni se desplaza con el scroll.
//
// NADA SE PINTA POR HABER PULSADO UN BOTON. Cada widget se llena desde un
// topic. Pulsar manda una peticion y no cambia nada en pantalla; la pantalla
// cambia cuando el sistema dice que algo cambio. Se siente menos reactiva, y es
// la diferencia entre una pantalla y una en la que se puede confiar.

#ifndef BARC_GUI__VENTANA_HPP_
#define BARC_GUI__VENTANA_HPP_

#include <string>
#include <vector>

#include <functional>

#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QToolButton>
#include <QFrame>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QMenu>
#include <QPushButton>
#include <QStringList>
#include <QTabWidget>
#include <QTextEdit>

#include "barc_gui/paneles_estado.hpp"
#include "barc_gui/pestanas.hpp"
#include "barc_gui/puente.hpp"
#include "barc_gui/vista.hpp"

namespace barc_gui
{

/// La tipografia de los numeros que se leen de un vistazo.
/**
 * Monoespaciada para que las columnas no bailen: con una proporcional, un
 * -100.0 y un 99.9 no acaban en la misma columna y el ojo tiene que releer
 * cada linea en vez de barrerlas.
 */
QFont mono(int punto = 9);

/// Una etiqueta que avisa cuando la pulsan.
class Pulsable : public QLabel
{
  Q_OBJECT

public:
  using QLabel::QLabel;

signals:
  void pulsada();

protected:
  void mousePressEvent(QMouseEvent * evento) override;
};

/// Que hace el brazo y que aceptara.
/**
 * El banner es a proposito mas pequeno que el boton de paro. Los dos son
 * franjas de color en la misma columna, y si compiten por la mirada pierde el
 * que importa con prisa.
 */
class PanelModo : public QGroupBox
{
  Q_OBJECT

public:
  /// `ajeno` traduce lo que redactan otros nodos. Se recibe como funcion y no
  /// como puntero al puente para que el panel no pueda hablar con ROS: aqui
  /// solo se pinta.
  /// `compacto` deja SOLO la franja de color: ni el detalle ni los permisos.
  /**
   * Asi es como va en el menu de movimiento, donde la pregunta no es "que
   * pasa" sino "puedo mover ahora". Repetir alli el panel entero de la pestana
   * de estado seria decir dos veces lo mismo y quitarle sitio al jog.
   */
  explicit PanelModo(std::function<QString(const QString &)> ajeno,
    bool compacto = false);
  void actualizar(const Puente::Estado & estado);
  void desconectado();
  void retraducir();

signals:
  /// El banner es pulsable: lleva a la alarma que esta impidiendo mover.
  void pulsado();

private:
  std::function<QString(const QString &)> ajeno_;
  bool compacto_ {false};
  void pintar(const QString & texto, const QString & color);

  Pulsable * banner_ {nullptr};
  QLabel * detalle_ {nullptr};
  QLabel * permisos_ {nullptr};
  bool hay_estado_ {false};
  Puente::Estado ultimo_;
};

/// Un desplegable al que la rueda del raton no le cambia el valor.
/**
 * Dentro de un area que se desplaza, la rueda sobre un desplegable cambia SU
 * valor en vez de mover el panel. Paso usandolo: se cambio el marco de
 * referencia sin querer, y con el el significado de todos los numeros de al
 * lado. Se IGNORA el evento, no se consume, para que suba al area y el panel se
 * mueva, que es lo que se estaba pidiendo.
 *
 * Vale igual para las casillas numericas del jog, que tienen el mismo problema.
 */
class SinRueda : public QComboBox
{
  Q_OBJECT

public:
  using QComboBox::QComboBox;

protected:
  void wheelEvent(QWheelEvent * evento) override;
};

/// La caja de texto de las ordenes, con historial en las flechas.
class LineaComando : public QLineEdit
{
  Q_OBJECT

public:
  LineaComando();

protected:
  void keyPressEvent(QKeyEvent * evento) override;

private:
  QStringList historial_;
  int indice_ {-1};
  friend class Ventana;
};

/// Lo que el sistema ha ido diciendo.
/**
 * SE MUESTRA TODO, SIEMPRE. Sin filtro: ocho lineas caben de sobra en la
 * memoria de nadie, el resto se desplaza, y un selector que se queda puesto en
 * "solo errores" esconde justo la linea que explicaba el error.
 *
 * Dos clases de linea, separadas a proposito: la de otro nodo llega redactada y
 * se guarda EL ORIGINAL; la propia se guarda como clave y argumentos. Guardar
 * lo mostrado dejaria medio panel en el idioma anterior al cambiar.
 *
 * A line from another node is shown through `ajeno`, the bridge's translation
 * cache: the nodes write in English and the operator may be reading Spanish.
 * The first paint shows the original; when the translation arrives the window
 * calls `retraducir()` and the panel is painted again.
 */
class PanelRegistro : public QWidget
{
  Q_OBJECT

public:
  explicit PanelRegistro(std::function<QString(const QString &)> ajeno);
  void anadir(const Puente::Evento & evento);
  void anadirPropia(int nivel, const QString & clave,
    const QString & a1, const QString & a2);
  void vaciar();
  void retraducir();

private:
  struct Linea
  {
    int nivel;
    QString fuente;
    QString texto;     // de otro nodo: el original
    QString clave;     // propia: la clave
    QString a1, a2;
  };

  void escribir(const Linea & linea);
  void repintar();

  std::function<QString(const QString &)> ajeno_;
  QTextEdit * vista_ {nullptr};
  std::vector<Linea> lineas_;
};

class Ventana : public QMainWindow
{
  Q_OBJECT

public:
  explicit Ventana(Puente * puente);

  /// Monta la vista 3D. Se llama DESPUES de `show()`: el render de RViz
  /// necesita una ventana nativa que antes de ensenarla todavia no existe.
  void arrancarVista();

  /// Se llama al salir por cualquier via, tambien por `app.quit()`.
  void soltarRecursos();

public slots:
  void alRecibirEstado(barc_interfaces::msg::SystemState::ConstSharedPtr estado);
  void alRecibirAlarmas(barc_interfaces::msg::ActiveAlarms::ConstSharedPtr alarmas);
  void alRecibirJuntas(barc_gui::LecturaJuntas juntas);
  void alRecibirTcp(barc_gui::LecturaTcp tcp);
  void alRecibirNodos(barc_gui::LecturaNodos nodos);
  /// Llego traduccion nueva de texto ajeno: se vuelve a pintar lo que la usa.
  void alLlegarTraducciones();
  void alCambiarFps(double fps);
  void alRecibirEvento(barc_interfaces::msg::EventLog::ConstSharedPtr evento);
  void alCambiarConexion(bool conectada);
  /// Lo que link_manager publica en /link_state.
  void alRecibirPuerto(barc_gui::EstadoPuerto puerto);
  void alRecibirLineaPropia(int nivel, QString clave, QString a1, QString a2);

protected:
  void closeEvent(QCloseEvent * evento) override;

private:
  QWidget * construirColumna();
  QWidget * construirPestanaEstado();
  static QWidget * conScroll(QWidget * contenido);
  void construirMenus();
  void retraducir();
  void barraEstado();
  void cambiarIdioma(Idioma idioma);
  void paroPulsado();
  bool comandoLocal(const QString & texto);
  void mandarComando();
  void lanzarDesapegado(const QString & orden);
  void reiniciarCapa();
  void acercaDe();
  void refrescarAlarmas();
  void verAlarmas();
  void verAlarmaBloqueante();
  void refrescarPosicion();
  void abrirGazebo();
  /// Abre el acompanamiento del reinicio y apunta a quien hay que esperar.
  void empezarReinicio(const LecturaNodos & antes);
  /// Va tachando nodos segun vuelven. Se cierra sola cuando estan todos.
  void seguirReinicio(const LecturaNodos & ahora);

  Puente * puente_ {nullptr};
  bool hay_estado_ {false};
  /// El puerto publicado, para el titulo: BARC Sim con SIM, BARC con el resto.
  uint8_t puerto_actual_ {0};
  /// La ultima /link_state, y si llego alguna: al volver /system_state se
  /// repinta con ella (E-16), porque link_manager no la republica.
  EstadoPuerto puerto_;
  bool hay_puerto_ {false};
  Puente::Estado ultimo_;

  QMenu * m_archivo_ {nullptr};
  QMenu * m_idioma_ {nullptr};
  QMenu * m_extras_ {nullptr};
  QMenu * m_ayuda_ {nullptr};
  QAction * a_gazebo_ {nullptr};
  /// Los botones de la tira que abren cada desplegable. Su texto es lo que se
  /// lee arriba; el titulo del QMenu no se ve en ningun sitio.
  QToolButton * b_archivo_ {nullptr};
  QToolButton * b_extras_ {nullptr};
  QToolButton * b_ayuda_ {nullptr};
  /// Las pestanas viven en la barra de arriba, no en una fila propia, y son
  /// BOTONES y no acciones de menu. Ver construirMenus() para el por que.
  std::vector<QToolButton *> contextos_;
  QAction * a_salir_ {nullptr};
  QAction * a_acerca_ {nullptr};
  QAction * a_idioma_[kNumIdiomas] {nullptr, nullptr};

  QTabWidget * ribbon_ {nullptr};
  PestanaMovimiento * movimiento_ {nullptr};
  PanelModo * modo_ {nullptr};
  PanelAlarmas * alarmas_ {nullptr};
  DialogoAlarmas * dialogo_ {nullptr};
  PanelEnlace * enlace_ {nullptr};
  PanelPosicion * posicion_ {nullptr};
  PanelJuntas * juntas_ {nullptr};
  PanelNodos * nodos_ {nullptr};
  QCheckBox * avanzado_ {nullptr};
  QLabel * esquina_ {nullptr};
  QLabel * fps_ {nullptr};

  // El acompanamiento del reinicio. Sin esto la interfaz se queda muda entre
  // veinte y treinta segundos y no hay forma de saber si el reinicio va o si se
  // colgo, que es cuando la gente vuelve a pulsar el boton.
  QDialog * dlg_reinicio_ {nullptr};
  QLabel * lbl_reinicio_ {nullptr};
  QLabel * lista_reinicio_ {nullptr};
  QStringList esperados_;
  /// Si ya se ha visto irse a alguien. El mismo guardia que lleva el vigilante:
  /// sin el, la ventana se cierra sola en el primer latido -- antes de que la
  /// orden de matar haya llegado -- y parece que no ha hecho nada.
  bool reinicio_empezo_ {false};
  qint64 reinicio_desde_ {0};

  // Lo que se ve AHORA y lo que hay LEVANTADO son dos listas distintas, y hace
  // falta pintar la union de las dos. Ver refrescarAlarmas().
  std::vector<barc_interfaces::msg::Alarm> condiciones_;
  std::vector<barc_interfaces::msg::Alarm> activas_;
  LecturaTcp tcp_;
  QPushButton * b_home_ {nullptr};
  QPushButton * b_cero_ {nullptr};
  /// X=0, Y=0, Z=0. El texto no se traduce -- es notacion, no idioma.
  QPushButton * b_cero_eje_[3] {nullptr, nullptr, nullptr};
  QPushButton * paro_ {nullptr};
  bool paro_enclavado_ {false};
  PanelRegistro * registro_ {nullptr};
  LineaComando * comando_ {nullptr};
  Vista * vista_ {nullptr};
};

}  // namespace barc_gui

#endif  // BARC_GUI__VENTANA_HPP_
