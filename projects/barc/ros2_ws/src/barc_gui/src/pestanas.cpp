#include "barc_gui/pestanas.hpp"

#include "barc_gui/colores.hpp"

#include <cmath>

#include <QButtonGroup>
#include <QFrame>
#include <QHBoxLayout>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QVBoxLayout>

#include "barc_gui/ventana.hpp"

namespace barc_gui
{

namespace
{
// Los botones de la cruceta son cuadrados y grandes: se pulsan mirando el
// brazo, no la pantalla, y un boton pequeno obliga a mirar donde se pincha.
constexpr int kLadoBoton = 34;

/// Una raya vertical para separar dos grupos de la misma fila.
QFrame * rayaVertical()
{
  auto * raya = new QFrame();
  raya->setFrameShape(QFrame::VLine);
  raya->setFrameShadow(QFrame::Plain);
  raya->setStyleSheet(QStringLiteral("color: #999;"));
  return raya;
}

/// Una raya horizontal, para partir un grupo en sus dos mitades.
QFrame * rayaHorizontal()
{
  auto * raya = new QFrame();
  raya->setFrameShape(QFrame::HLine);
  raya->setFrameShadow(QFrame::Plain);
  raya->setStyleSheet(QStringLiteral("color: #ccc;"));
  return raya;
}

}  // namespace

// ============================================================== coordenadas
PanelCoordenadas::PanelCoordenadas(Puente * puente)
: puente_(puente)
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(4);

  // Dos bloques en dos columnas: posicion a la izquierda, orientacion a la
  // derecha. Uno debajo del otro haria la pestana el doble de larga por seis
  // numeros.
  auto * rej = new QGridLayout();
  rej->setHorizontalSpacing(10);
  rej->setVerticalSpacing(1);

  e_posicion_ = new QLabel();
  e_posicion_->setAlignment(Qt::AlignCenter);
  e_posicion_->setStyleSheet(QStringLiteral("color: #888; font-size: 8pt;"));
  e_orientacion_ = new QLabel();
  e_orientacion_->setAlignment(Qt::AlignCenter);
  e_orientacion_->setStyleSheet(QStringLiteral("color: #888; font-size: 8pt;"));
  // Lo que ata las griegas con los botones RX/RY/RZ es el color, y por si no
  // basta, se dice al pasar por encima.
  e_orientacion_->setToolTip(T("coord_orientacion_ayuda"));
  rej->addWidget(e_posicion_, 0, 0, 1, 3);
  rej->addWidget(e_orientacion_, 0, 4, 1, 3);

  // fromUtf8 Y NO fromLatin1. Estos literales estan en UTF-8, donde un grado
  // son DOS bytes; fromLatin1 pinta cada byte por separado y sale "Â°". No da
  // error de compilacion ni de ejecucion: solo se ve en pantalla, y solo si
  // alguien mira. Se probo con letras griegas y el sintoma fue justo ese.
  static const char * const kEjes[6] = {"X", "Y", "Z", "R", "P", "Y"};
  // Los tres angulares los reescribe retraducir() con la unidad que toque;
  // aqui solo se deja algo para que la columna nazca con su ancho.
  static const char * const kUnidad[6] = {"mm", "mm", "mm", "grad", "grad", "grad"};
  for (int i = 0; i < 6; ++i) {
    const int columna = (i < 3) ? 0 : 4;
    const int fila = (i % 3) + 1;

    auto * eje = new QLabel(QString::fromUtf8(kEjes[i]));
    auto * f = new QFont();
    f->setBold(true);
    eje->setFont(*f);
    eje->setStyleSheet(QStringLiteral("color: %1;")
      .arg(QString::fromLatin1(kColorEje[i % 3])));
    eje->setFixedWidth(14);

    valor_[i] = new QLabel();
    valor_[i]->setFont(mono(11));
    valor_[i]->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    valor_[i]->setMinimumWidth(72);

    unidad_[i] = new QLabel(QString::fromUtf8(kUnidad[i]));
    unidad_[i]->setStyleSheet(QStringLiteral("color: #888; font-size: 8pt;"));
    auto * unidad = unidad_[i];

    rej->addWidget(eje, fila, columna);
    rej->addWidget(valor_[i], fila, columna + 1);
    rej->addWidget(unidad, fila, columna + 2);
  }
  rej->addWidget(rayaVertical(), 0, 3, 4, 1);
  // Los dos bloques, centrados en la columna: el hueco sobrante se reparte a
  // los lados en vez de dejarlo todo a la derecha.
  auto * centrado = new QHBoxLayout();
  centrado->setContentsMargins(0, 0, 0, 0);
  centrado->addStretch(1);
  centrado->addLayout(rej);
  centrado->addStretch(1);
  col->addLayout(centrado);

  // Los angulos de junta, en UNA linea y debajo de las coordenadas. Es la
  // tercera forma de decir donde esta el brazo -- posicion, orientacion y
  // configuracion -- y la unica que dice CUAL de las infinitas maneras de
  // llegar al mismo punto esta usando. En una linea porque aqui solo hace
  // falta el numero; el detalle por junta, con su encoder, esta en estado.
  juntas_ = new QLabel();
  // En texto con formato, para poder pintar los separadores mas flojos que las
  // lecturas. Todo del mismo gris, la raya compite con el numero.
  juntas_->setTextFormat(Qt::RichText);
  juntas_->setFont(mono(9));
  juntas_->setStyleSheet(QStringLiteral("color: #555;"));
  juntas_->setAlignment(Qt::AlignCenter);
  col->addWidget(juntas_);

  col->addWidget(rayaHorizontal());

  // El espacio de trabajo, aqui, porque es donde se ven sus numeros. ELEGIR NO
  // ES MARCAR: el cero de un espacio se pone con PONER CERO, que esta en el
  // bloque permanente de abajo, y cae donde este la punta.
  auto * fila = new QHBoxLayout();
  fila->setSpacing(6);
  e_espacio_ = new QLabel();
  espacio_ = new SinRueda();
  connect(espacio_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int i) {
      if (poniendo_espacio_ || i < 0) {
        return;
      }
      puente_->pedir(QStringLiteral("set_work_space"),
        i == 0 ? QStringLiteral("abs") : QString::number(i));
    });
  fila->addWidget(e_espacio_);
  fila->addWidget(espacio_, 1);
  col->addLayout(fila);

  // Solo cuando el espacio elegido esta vacio. Un aviso permanente es ruido, y
  // el hueco que deja al aparecer no mueve nada de arriba porque esta al final
  // del grupo.
  aviso_ = new QLabel();
  aviso_->setWordWrap(true);
  aviso_->setStyleSheet(QStringLiteral(
      "background: #fff3cd; color: #5c4400; border: 1px solid #d9a520;"
      " border-radius: 3px; padding: 3px;"));
  aviso_->setVisible(false);
  col->addWidget(aviso_);

  retraducir();
}

void PanelCoordenadas::ponerTcp(const LecturaTcp & tcp)
{
  tcp_ = tcp;
  pintar();
}

void PanelCoordenadas::ponerJuntas(const LecturaJuntas & juntas)
{
  ultimas_juntas_ = juntas;
  if (juntas.isEmpty()) {
    juntas_->setText(T("sin_juntas"));
    return;
  }
  QStringList trozos;
  for (const auto & j : juntas) {
    QString corto = j.nombre;
    corto.replace(QLatin1String("joint_"), QLatin1String("J"));
    trozos << corto + QStringLiteral(" ") + unidades().formatear(j.grados);
  }
  // UNA RAYA ENTRE LECTURA Y LECTURA. Con seis numeros seguidos separados solo
  // por espacios, el ojo junta el valor de una junta con el nombre de la
  // siguiente -- "-74.15 J5" se lee de corrido -- y hay que contar para saber
  // de quien es cada cifra. La raya corta eso y ocupa un caracter.
  //
  // Mas floja que las cifras a proposito: separa sin leerse. Y una sola, no dos
  // espacios y una: con seis juntas cada caracter de mas es un decimal de menos
  // que cabe en la columna.
  juntas_->setText(trozos.join(QStringLiteral(
        " <span style=\"color:#bbb\">│</span> ")));
}

void PanelCoordenadas::actualizar(const barc_interfaces::msg::SystemState & estado)
{
  origen_[0] = estado.work_origin[0] * 1000.0;
  origen_[1] = estado.work_origin[1] * 1000.0;
  origen_[2] = estado.work_origin[2] * 1000.0;
  origen_puesto_ = estado.work_origin_set;
  espacio_activo_ = static_cast<int>(estado.active_work_space);

  // El desplegable ensena lo que el sistema dice que esta activo, no lo que se
  // pidio. Si mode_manager rechazo el cambio, vuelve solo al que habia y el
  // motivo esta en el registro.
  if (espacio_->currentIndex() != espacio_activo_) {
    poniendo_espacio_ = true;
    espacio_->setCurrentIndex(espacio_activo_);
    poniendo_espacio_ = false;
  }
  pintar();
}

void PanelCoordenadas::pintar()
{
  if (!tcp_.valida) {
    for (auto * v : valor_) {
      v->setText(T("sin_dato"));
    }
    aviso_->setVisible(false);
    return;
  }

  // Los numeros salen EN EL ESPACIO ELEGIDO. Con el absoluto, el origen que
  // publica el sistema son tres ceros, asi que la resta no hace nada y no hay
  // que preguntar en que espacio se esta.
  // Los tres primeros son milimetros y no cambian; los tres ultimos son
  // angulos y salen en la unidad que este puesta. Los decimales tambien: en
  // radianes, un grado son 0,017 y con un decimal se veria como cero.
  const double v[6] = {
    tcp_.x - origen_[0], tcp_.y - origen_[1], tcp_.z - origen_[2],
    unidades().mostrar(tcp_.rx), unidades().mostrar(tcp_.ry),
    unidades().mostrar(tcp_.rz)};
  for (int i = 0; i < 6; ++i) {
    const int dec = (i < 3) ? 1 : unidades().decimales();
    valor_[i]->setText(QStringLiteral("%1").arg(v[i], 0, 'f', dec));
  }

  // Un espacio relativo sin cero marcado ensena la posicion de maquina, que no
  // es lo que el operador cree estar leyendo. Se dice.
  const bool vacio = espacio_activo_ != 0 && !origen_puesto_;
  aviso_->setVisible(vacio);
}

void PanelCoordenadas::retraducir()
{
  // SIN TITULO. El bloque se describe solo -- seis numeros con su eje delante
  // no necesitan que nadie diga que son coordenadas -- y la palabra se solapaba
  // con lo de al lado. Se queda el recuadro, que es lo que agrupa.
  setTitle(QString());
  e_posicion_->setText(T("coord_posicion"));
  e_orientacion_->setText(T("coord_orientacion"));
  e_espacio_->setText(T("espacio_trabajo"));
  ponerJuntas(ultimas_juntas_);
  for (int i = 3; i < 6; ++i) {
    unidad_[i]->setText(unidades().nombre());
  }
  espacio_->setToolTip(T("espacio_ayuda"));
  aviso_->setText(T("espacio_sin_cero"));

  const int elegido = espacio_->currentIndex();
  {
    const QSignalBlocker b(espacio_);
    espacio_->clear();
    espacio_->addItem(T("espacio_absoluto"));
    for (int i = 1; i <= 3; ++i) {
      espacio_->addItem(T("espacio_relativo").arg(i));
    }
    espacio_->setCurrentIndex(elegido < 0 ? 0 : elegido);
  }
  pintar();
}

// ================================================================ movimiento
PestanaMovimiento::PestanaMovimiento(Puente * puente)
: puente_(puente)
{
  auto * fuera = new QVBoxLayout(this);
  fuera->setContentsMargins(0, 0, 0, 0);
  fuera->setSpacing(0);

  // ANCLADOS, fuera del scroll: el modo y las coordenadas. Son las dos cosas
  // que hay que poder mirar MIENTRAS se mueve el brazo -- si acepta ordenes, y
  // donde esta la punta -- y las dos dejarian de verse justo al bajar a los
  // botones, que es cuando hacen falta.
  //
  // El modo va en compacto, solo la franja de color: la pregunta en este menu
  // es "puedo mover", no "que pasa"; el detalle y los permisos estan en la
  // pestana de estado.
  modo_ = new PanelModo([this](const QString & s) {return puente_->texto(s);},
      true);
  modo_->setContentsMargins(4, 4, 4, 2);
  fuera->addWidget(modo_);

  coords_ = new PanelCoordenadas(puente_);
  coords_->setContentsMargins(4, 0, 4, 0);
  fuera->addWidget(coords_);

  auto * scroll = new QScrollArea();
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  auto * dentro = new QWidget();
  auto * col = new QVBoxLayout(dentro);
  col->setContentsMargins(4, 2, 4, 4);
  col->setSpacing(6);
  scroll->setWidget(dentro);
  fuera->addWidget(scroll, 1);

  // ------------------------------------------------------------------- jog
  // SIN SELECTOR DE MARCO. Estuvo aqui y sobraba: pedia elegir entre
  // `base_link` y `end_efector` como si fueran dos sitios distintos desde los
  // que trabajar, cuando lo unico que se mueve es la punta y la base no se
  // mueve nunca. Al operador le quedaban dos cosas llamadas "referencia" -- el
  // marco y el espacio de trabajo -- que significaban cosas distintas, y un
  // selector modal que cambia lo que hacen TODOS los demas botones sin decirlo
  // es justo lo que esta ventana lleva evitando desde el principio.
  //
  // Lo que si se elige es el cero desde el que se leen las coordenadas, y eso
  // vive en el panel de coordenadas. El marco activo se sigue ENSENANDO en la
  // pestana de estado: el mando puede cambiarlo, y algo que puede cambiar solo
  // tiene que poder mirarse.
  g_jog_ = new QGroupBox();
  auto * cj = new QVBoxLayout(g_jog_);
  cj->setSpacing(5);

  // DOS pasos porque input_router lleva dos, uno lineal y otro angular. Una
  // sola casilla obligaria a elegir cual se esta tocando, y equivocarse ahi
  // mueve el brazo diez veces lo que se queria.
  //
  // Y una LISTA en vez de una casilla libre, como en bCNC. Un paso continuo
  // deja teclear 0.01 mm y este brazo no puede darlo: un micropaso de J1 -- la
  // de menor reduccion y mayor palanca -- mueve la punta 0.45 mm a 1/8. La
  // cinematica inversa resolvera ese 0.01 sin quejarse y el brazo no se movera,
  // o se movera otra cosa; ofrecerlo es una pantalla que miente.
  //
  // Los valores son PARAMETROS y no constantes. El 0.45 sale de suponer 1/8 de
  // microstepping, que nadie ha fijado todavia; el dia que se fije, la lista
  // cambia sin tocar codigo. La estimacion entera esta en el README de
  // arm_description.
  e_paso_ = new QLabel();
  paso_mm_ = new SinRueda();
  paso_deg_ = new SinRueda();
  for (auto * c : {paso_mm_, paso_deg_}) {
    c->setMaximumWidth(84);
  }
  pasos_mm_ = puente_->pasosLineales();
  pasos_deg_ = puente_->pasosAngulares();
  // Se abre en 1 mm y 1 grado, no en el paso mas fino de la lista. El minimo
  // es para afinar al final de un acercamiento, y arrancar ahi obliga a subirlo
  // en cuanto se quiere ir a algun sitio -- todas las sesiones empezarian
  // cambiandolo. El uno es el paso neutro: mueve lo justo para ver que se
  // movio, y de ahi se sube o se baja con los multiplicadores.
  auto cerca_de_uno = [](const std::vector<double> & lista) {
      if (lista.empty()) {
        return 1.0;
      }
      double mejor = lista[0];
      for (double v : lista) {
        if (std::abs(v - 1.0) < std::abs(mejor - 1.0)) {
          mejor = v;
        }
      }
      return mejor;
    };
  paso_mm_valor_ = cerca_de_uno(pasos_mm_);
  paso_deg_grados_ = cerca_de_uno(pasos_deg_);
  connect(paso_mm_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int i) {
      if (i < 0 || i >= static_cast<int>(pasos_mm_.size())) {
        return;
      }
      paso_mm_valor_ = pasos_mm_[i];
      mandarPaso();
    });
  connect(paso_deg_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int i) {
      if (i < 0 || i >= static_cast<int>(pasos_deg_.size())) {
        return;
      }
      paso_deg_grados_ = pasos_deg_[i];
      mandarPaso();
    });

  por10_ = new QPushButton(QStringLiteral("×10"));
  entre10_ = new QPushButton(QStringLiteral("÷10"));
  // El interruptor de unidad, con los multiplicadores: es donde se teclea un
  // angulo por primera vez, y ahi es donde se pregunta uno en que unidad esta.
  // Cambia como se leen los angulos en TODA la ventana, no solo aqui.
  unidad_ = new QPushButton();
  // Un poco mas ancho que los multiplicadores: "grad" no cabe en 38.
  unidad_->setFixedWidth(48);
  connect(unidad_, &QPushButton::clicked, this, [this]() {
      unidades().alternar();
      emit unidadCambio();
    });

  por10_->setFixedWidth(38);
  entre10_->setFixedWidth(38);
  connect(por10_, &QPushButton::clicked, this, [this]() {escalarPaso(10.0);});
  connect(entre10_, &QPushButton::clicked, this, [this]() {escalarPaso(0.1);});

  // AGRUPADOS POR LO QUE AFECTAN, no por tipo de control: primero el paso
  // lineal con sus multiplicadores, luego el angular con su unidad, y una raya
  // entre medias. Antes los cuatro botones iban seguidos al final y no habia
  // forma de saber que el ×10 tocaba los milimetros y el °/rad los grados;
  // puestos asi no hay que explicarlo.
  auto * fila_paso = new QHBoxLayout();
  fila_paso->setSpacing(3);
  fila_paso->addWidget(e_paso_);
  fila_paso->addWidget(paso_mm_, 1);
  fila_paso->addWidget(por10_);
  fila_paso->addWidget(entre10_);
  fila_paso->addWidget(rayaVertical());
  fila_paso->addWidget(paso_deg_, 1);
  fila_paso->addWidget(unidad_);

  // El paso va DEBAJO de los botones, no encima. Se toca una vez y luego se
  // pulsa muchas: arriba se lleva la primera mirada cada vez que se vuelve a
  // la pestana, cuando lo que se busca son las flechas.
  cj->addWidget(construirCruceta());
  cj->addWidget(rayaHorizontal());
  cj->addWidget(construirJuntas());
  cj->addWidget(rayaHorizontal());
  cj->addLayout(fila_paso);
  col->addWidget(g_jog_);

  // ------------------------------------------------------------------ metas
  g_metas_ = new QGroupBox();
  auto * cm = new QVBoxLayout(g_metas_);
  cm->setSpacing(6);
  cm->addWidget(construirMetas());
  col->addWidget(g_metas_);

  col->addStretch(1);
  retraducir();
}

QPushButton * PestanaMovimiento::botonJog(const QString & etiqueta, const QString & eje)
{
  auto * b = new QPushButton(etiqueta);
  b->setFixedSize(kLadoBoton, kLadoBoton);
  b->setAutoRepeat(true);
  // Se repite mientras se mantiene, pero espaciado: motion_controller DESCARTA
  // un paso que llega mientras otro corre, asi que repetir mas rapido que un
  // paso solo tira peticiones al suelo y da la impresion de que la interfaz no
  // responde.
  b->setAutoRepeatDelay(400);
  b->setAutoRepeatInterval(250);
  connect(b, &QPushButton::clicked, this, [this, eje]() {
      puente_->pedir(QStringLiteral("jog"), eje);
    });
  return b;
}

QWidget * PestanaMovimiento::construirCruceta()
{
  // La cruceta de bCNC, con esquinas, con el HOME en el centro y con las
  // rotaciones a la derecha. El eje de simetria es la fila de la X: sus dos
  // botones son los que mandan, y el resto se cuelga de ellos.
  //
  // LAS ROTACIONES VAN EN ESTA MISMA REJILLA, no en un widget al lado. Puestas
  // aparte habia que centrarlas a ojo contra el pad, y no cuadraban: la fila de
  // etiquetas de arriba baja el centro del pad diez pixeles, asi que RY quedaba
  // por encima de la X. Compartiendo rejilla se alinean solas -- RX en la fila
  // de +Y, RY en la de la X, RZ en la de -Y -- y siguen cuadradas el dia que
  // cambie el tamano de un boton.
  auto * w = new QWidget();
  auto * caja = new QHBoxLayout(w);
  caja->setContentsMargins(0, 0, 0, 0);
  caja->addStretch(1);
  auto * rej = new QGridLayout();
  rej->setSpacing(3);
  caja->addLayout(rej);
  caja->addStretch(1);

  auto etiqueta = [](const QString & texto, int color) {
      auto * l = new QLabel(texto);
      l->setAlignment(Qt::AlignCenter);
      QFont f;
      f.setBold(true);
      l->setFont(f);
      l->setStyleSheet(QStringLiteral("color: %1;")
        .arg(QString::fromLatin1(kColorEje[color])));
      return l;
    };
  // El signo va FUERA de los botones, en la esquina que le toca: dentro habria
  // que elegir entre la flecha y el signo, y la flecha dice a que lado sin
  // leerla. Asi se sabe cual es el positivo sin tener que probar.
  auto signo = [](const QString & texto) {
      auto * l = new QLabel(texto);
      l->setAlignment(Qt::AlignCenter);
      l->setStyleSheet(QStringLiteral("color: #999; font-size: 8pt;"));
      return l;
    };

  // Columna 0: la Z, con su signo a la izquierda de cada boton.
  rej->addWidget(etiqueta(QStringLiteral("Z"), 2), 0, 1);
  rej->addWidget(signo(QStringLiteral("+")), 1, 0);
  rej->addWidget(botonJog(QStringLiteral("▲"), QStringLiteral("+z")), 1, 1);
  rej->addWidget(signo(QStringLiteral("−")), 3, 0);
  rej->addWidget(botonJog(QStringLiteral("▼"), QStringLiteral("-z")), 3, 1);

  auto * hueco = new QLabel();
  hueco->setFixedWidth(14);
  rej->addWidget(hueco, 2, 2);

  // Columnas 3..5: la cruceta de X e Y, con la X como eje de simetria.
  // Los signos de la Y comparten columna con el boton de +X, que es ancho, asi
  // que se pegan al borde IZQUIERDO de esa celda para quedar tan cerca de su
  // boton como los de la Z del suyo. Alinear es mas barato que partir la
  // rejilla en una columna mas, y no descoloca la simetria de la X.
  // La cruceta de nueve. Las ESQUINAS mandan los dos ejes en UN SOLO JogStep:
  // en dos peticiones no funcionarian, porque motion_controller descarta la
  // segunda mientras corre la primera y el brazo se iria en un solo eje sin que
  // nada lo dijera. El mensaje lleva un Vector3, asi que la diagonal cabe
  // entera, se resuelve con una sola cinematica inversa y sale un movimiento
  // recto -- no un escalon.
  //
  // Los signos de la Y se pegan al borde IZQUIERDO de su celda para quedar tan
  // cerca de su boton como los de la Z del suyo.
  rej->addWidget(etiqueta(QStringLiteral("Y"), 1), 0, 4);
  rej->addWidget(botonJog(QStringLiteral("◤"), QStringLiteral("-x+y")), 1, 3);
  rej->addWidget(botonJog(QStringLiteral("▲"), QStringLiteral("+y")), 1, 4);
  rej->addWidget(botonJog(QStringLiteral("◥"), QStringLiteral("+x+y")), 1, 5);
  rej->addWidget(signo(QStringLiteral("+")), 1, 6, Qt::AlignLeft | Qt::AlignVCenter);

  rej->addWidget(signo(QStringLiteral("−")), 2, 2);
  rej->addWidget(botonJog(QStringLiteral("◀"), QStringLiteral("-x")), 2, 3);
  rej->addWidget(botonHome(), 2, 4);
  rej->addWidget(botonJog(QStringLiteral("▶"), QStringLiteral("+x")), 2, 5);
  rej->addWidget(signo(QStringLiteral("+")), 2, 6);

  rej->addWidget(botonJog(QStringLiteral("◣"), QStringLiteral("-x-y")), 3, 3);
  rej->addWidget(botonJog(QStringLiteral("▼"), QStringLiteral("-y")), 3, 4);
  rej->addWidget(botonJog(QStringLiteral("◢"), QStringLiteral("+x-y")), 3, 5);
  rej->addWidget(signo(QStringLiteral("−")), 3, 6, Qt::AlignLeft | Qt::AlignVCenter);

  // La X va FUERA del pad. En el centro no se sabia si nombraba las flechas
  // horizontales o las verticales, y ademas ese hueco es del HOME.
  // Va al extremo POSITIVO de su eje, que es donde estan tambien la Y y la Z de
  // los suyos: la etiqueta marca hacia donde crece.
  auto * eje_x = etiqueta(QStringLiteral("X"), 0);
  eje_x->setContentsMargins(4, 0, 0, 0);
  rej->addWidget(eje_x, 2, 7);

  anadirRotaciones(rej);
  return w;
}

QPushButton * PestanaMovimiento::botonHome()
{
  // El centro del pad, que es el unico sitio de la cruceta al que no le
  // corresponde una direccion: desde el centro no se va a ningun lado, se
  // VUELVE. Es lo que hace bCNC con el mismo hueco.
  //
  // REDONDO a proposito. Los ocho de alrededor son cuadrados y mandan un paso;
  // este manda un movimiento entero hasta el origen, y que se distinga sin leer
  // evita pulsarlo creyendo que se avanza un milimetro. No lleva autoRepeat por
  // lo mismo: mantenerlo pulsado no significa nada.
  //
  // El mismo HOME del bloque de abajo, no otro: el origen depende del espacio
  // elegido -- en absoluto son los ceros de las juntas, en un espacio relativo
  // es su origen -- y esa decision vive en input_router, no aqui.
  home_pad_ = new QPushButton(QStringLiteral("⌂"));
  home_pad_->setFixedSize(kLadoBoton, kLadoBoton);
  home_pad_->setStyleSheet(QStringLiteral(
      "QPushButton { border-radius: %1px; border: 1px solid #b0b0b0;"
      " background: #f2f2f2; font-size: 15pt; }"
      "QPushButton:hover { background: #e6e6e6; }"
      "QPushButton:pressed { background: #d8d8d8; }").arg(kLadoBoton / 2));
  connect(home_pad_, &QPushButton::clicked, this, [this]() {
      puente_->pedir(QStringLiteral("home"));
    });
  return home_pad_;
}

void PestanaMovimiento::anadirRotaciones(QGridLayout * rej)
{
  // Apiladas, y a la derecha del pad. En fila debajo se llevaban un alto entero
  // del modulo para tres pares de botones mientras el ancho que sobra junto al
  // pad se quedaba vacio. En columna caben en ese hueco y el jog se acorta, que
  // es lo que escasea en una barra lateral.
  //
  // La raya separa los dos espacios. Sin ella, seis botones seguidos se leen
  // como un solo bloque, y no lo son: a la izquierda se mueve la punta, a la
  // derecha se gira.
  //
  // La misma raya que separa el resto de la ventana, no una propia. Es un
  // separador, no un borde: en negro pesaba mas que los botones que separa y se
  // convertia en lo primero que se mira del modulo.
  auto * hueco_izq = new QLabel();
  hueco_izq->setFixedWidth(11);
  rej->addWidget(hueco_izq, 2, 8);
  rej->addWidget(rayaVertical(), 0, 9, 4, 1);
  auto * hueco_der = new QLabel();
  hueco_der->setFixedWidth(11);
  rej->addWidget(hueco_der, 2, 10);

  const char * const giros[3] = {"rx", "ry", "rz"};
  for (int i = 0; i < 3; ++i) {
    auto * marca = new QLabel(QString::fromLatin1(giros[i]).toUpper());
    QFont f;
    f.setBold(true);
    marca->setFont(f);
    // A la DERECHA de su celda, para que las tres letras acaben donde empiezan
    // los botones y las dos columnas de mas y menos queden a plomo.
    marca->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    marca->setStyleSheet(QStringLiteral("color: %1;")
      .arg(QString::fromLatin1(kColorEje[i])));
    rej->addWidget(marca, i + 1, 11);
    rej->addWidget(botonJog(QStringLiteral("−"),
      QStringLiteral("-") + QString::fromLatin1(giros[i])), i + 1, 12);
    rej->addWidget(botonJog(QStringLiteral("+"),
      QStringLiteral("+") + QString::fromLatin1(giros[i])), i + 1, 13);
  }
}

QString PestanaMovimiento::nombreEspacio(int cual)
{
  return cual == 0 ? T("espacio_absoluto") : T("espacio_relativo").arg(cual);
}

QWidget * PestanaMovimiento::construirMetas()
{
  // IR A UN PUNTO, que es lo que el jog no sabe hacer: el jog llega a base de
  // pasos y esto va de una vez a un sitio sabido de antemano.
  //
  // TRES COLUMNAS EN UNA SOLA REJILLA: como se va, adonde, y con que se opera.
  // La rejilla es lo que las cuadra -- "libre" con la X, "recto" con la R,
  // "arco" con la r del propio arco -- y las cuadra SOLA. Con tres layouts
  // sueltos habia que igualar espaciados a ojo, y aguantaba hasta que alguien
  // cambiaba el alto de una casilla.
  //
  // LOS NUMEROS VAN EN EL ESPACIO QUE HAY ARRIBA. No lleva selector propio: se
  // escriben en el mismo espacio en el que se leen, y ese lo elige el selector
  // de las coordenadas. input_router le suma el origen del espacio activo y se
  // niega si ese espacio no tiene cero puesto, asi que escribir 100 lleva a
  // donde la pantalla dice 100.
  auto * w = new QWidget();
  auto * rej = new QGridLayout(w);
  rej->setContentsMargins(0, 0, 0, 0);
  rej->setHorizontalSpacing(4);
  rej->setVerticalSpacing(4);

  anadirCamino(rej);
  anadirCoordenadas(rej);
  anadirPuntos(rej);

  // Los dos huecos que separan las columnas se reparten lo que sobre. Un ancho
  // fijo dejaria la maqueta pegada a un lado en cuanto cambie la barra.
  rej->setColumnStretch(1, 1);
  rej->setColumnStretch(8, 1);

  // El punto ensenado se fue de aqui. Un punto que alguien ensenó vive en
  // route_manager y se elige de una lista, asi que su sitio es la pestana de
  // Rutas; escribir "ruta/punto" a mano era el apano de mientras. La accion
  // `goto` sigue estando, sin nadie que la pulse desde esta ventana.

  return w;
}

void PestanaMovimiento::anadirCamino(QGridLayout * rej)
{
  // Sin rotulo encima. "libre (PTP)", "recto (LIN)" y "arco (CIRC)" ya dicen de
  // que va la columna, y una palabra mas gasta el alto que esta maqueta vino a
  // recuperar.
  meta_ptp_ = new QRadioButton();
  meta_lin_ = new QRadioButton();
  meta_circ_ = new QRadioButton();
  meta_ptp_->setChecked(true);
  auto * grupo = new QButtonGroup(this);
  grupo->addButton(meta_ptp_);
  grupo->addButton(meta_lin_);
  grupo->addButton(meta_circ_);
  rej->addWidget(meta_ptp_, 0, 0);
  rej->addWidget(meta_lin_, 1, 0);
  rej->addWidget(meta_circ_, 2, 0);

  // CIRC CONGELADO (2026-08-31), y esta vez con el camino entero hecho detras.
  //
  // QUE HAY. La geometria resuelve barrido y sentido y se probo sola antes de
  // conectarla; Pilz recibe el punto intermedio y dibuja el arco -- medido, 20.5
  // mm de flecha donde tocaban 20.7 -- y el CIRC de las rutas, que nunca habia
  // volado, tambien manda ya su punto.
  //
  // POR QUE SE PARA IGUAL. Siguen saliendo casos que fallan, y el mas comun es
  // el peor: desde la postura de reposo J5 esta en cero, la muneca pierde un eje
  // y NINGUN arco sale de ahi. Un boton que falla justo donde el brazo arranca
  // no se puede ofrecer, y arreglarlo de verdad es trabajo que no cabe antes de
  // entregar el escrito.
  //
  // Se queda a la vista y apagado, como estuvo antes: el sitio es este y la
  // maqueta no se movera cuando vuelva. Descongelar es quitar este setEnabled,
  // devolver el connect de abajo y levantar los dos rechazos -- el de
  // input_router y el de motion_controller -- que estan marcados igual.
  meta_circ_->setEnabled(false);
  // connect(meta_circ_, &QRadioButton::toggled, this, [this](bool puesto) {
  //     meta_radio_->setEnabled(puesto);
  //     meta_angulo_->setEnabled(puesto);
  //     meta_giro_->setEnabled(puesto);
  //   });
}

void PestanaMovimiento::anadirCoordenadas(QGridLayout * rej)
{
  auto casilla = []() {
      auto * c = new QLineEdit();
      c->setFixedWidth(56);
      c->setAlignment(Qt::AlignRight);
      return c;
    };
  auto marca = [](const QString & texto, int color) {
      auto * l = new QLabel(texto);
      QFont f;
      f.setBold(true);
      l->setFont(f);
      // color < 0 es "esto no es un eje": la r y la alfa del arco no tienen a
      // que eje pertenecer, y pintarlas de uno diria algo que no es.
      if (color >= 0) {
        l->setStyleSheet(QStringLiteral("color: %1;")
          .arg(QString::fromLatin1(kColorEje[color])));
      }
      return l;
    };

  // Las letras del color de su eje, como en las coordenadas de arriba: es el
  // mismo numero, escrito en vez de leido.
  const char * const nombres[3] = {"X", "Y", "Z"};
  for (int i = 0; i < 3; ++i) {
    rej->addWidget(marca(QString::fromLatin1(nombres[i]), i), 0, 2 + i * 2);
    auto * c = casilla();
    meta_pos_.push_back(c);
    rej->addWidget(c, 0, 3 + i * 2);
  }

  // Orientacion. Sin interruptor: una casilla vacia ya significa "esa no la
  // pido", igual que arriba. Un boton que dijera lo mismo que dejar las tres en
  // blanco seria una segunda forma de decir lo mismo, y de contradecirla.
  const char * const giros[3] = {"R", "P", "Y"};
  for (int i = 0; i < 3; ++i) {
    rej->addWidget(marca(QString::fromLatin1(giros[i]), i), 1, 2 + i * 2);
    auto * c = casilla();
    meta_ori_.push_back(c);
    rej->addWidget(c, 1, 3 + i * 2);
  }

  // El arco, en la tercera fila y BAJO LAS COORDENADAS: son dos numeros mas del
  // destino, no una propiedad del camino.
  //
  // BARRIDO Y CEJA, los dos angulos. El radio no se pide porque no hace falta:
  // el principio y el final ya estan puestos, y dos puntos con el angulo que
  // abarcan dan el radio solos. La ceja si hace falta, porque el plano del arco
  // es otro grado de libertad y ningun numero sobre la forma lo decide.
  // Apagados con su boton: ver anadirCamino.
  e_circ_r_ = marca(QStringLiteral("θ"), -1);
  e_circ_a_ = marca(QStringLiteral("α"), -1);
  meta_radio_ = casilla();
  meta_angulo_ = casilla();
  meta_radio_->setEnabled(false);
  meta_angulo_->setEnabled(false);   // las enciende elegir el arco
  rej->addWidget(e_circ_r_, 2, 2);
  rej->addWidget(meta_radio_, 2, 3);
  rej->addWidget(e_circ_a_, 2, 4);
  rej->addWidget(meta_angulo_, 2, 5);

  // El sentido de giro, con un boton que alterna en vez de un signo escondido
  // en la ceja. "A la derecha o a la izquierda" es una pregunta que se contesta
  // mirando el brazo; "positivo o negativo" no lo es.
  meta_giro_ = new QPushButton();
  meta_giro_->setEnabled(false);   // lo enciende elegir el arco
  meta_giro_->setFixedWidth(56);   // el ancho de las casillas de arriba
  connect(meta_giro_, &QPushButton::clicked, this, [this]() {
      arco_horario_ = !arco_horario_;
      meta_giro_->setText(arco_horario_ ? QStringLiteral("CW")
                                        : QStringLiteral("CCW"));
    });
  // En la columna de las casillas, no en la de las etiquetas: asi queda a plomo
  // con la Z de arriba y con el mismo ancho.
  rej->addWidget(meta_giro_, 2, 7);
}

void PestanaMovimiento::anadirPuntos(QGridLayout * rej)
{
  // LOS PUNTOS SON DE LA SESION y no sobreviven a cerrar la ventana. Es una
  // simplificacion elegida: guardarlos en disco trae formato, sitio, version y
  // que hacer cuando el fichero es de otro brazo, y nada de eso hace falta para
  // lo que sirven -- marcar tres o cuatro sitios mientras se trabaja.
  // ANADIR Y BORRAR ARRIBA, la lista debajo a lo ancho. Antes la lista
  // compartia renglon con un boton y los dos salian estrechos: la lista cortaba
  // su propio texto y el boton tenia que llamarse "+" por no caber. Los dos
  // botones juntos si caben, porque son cortos, y la lista se queda con el
  // renglon entero.
  auto * f_botones = new QHBoxLayout();
  f_botones->setSpacing(3);
  meta_guardar_ = new QPushButton();
  connect(meta_guardar_, &QPushButton::clicked, this, [this]() {guardarPunto();});
  f_botones->addWidget(meta_guardar_, 1);
  meta_borrar_ = new QPushButton();
  connect(meta_borrar_, &QPushButton::clicked, this, [this]() {
      // BORRA EL PUNTO QUE ESTA ESCRITO, no el que la lista senale. Elegir uno
      // vuelca sus cifras a las casillas, asi que "lo escrito" y "el cargado"
      // son lo mismo mientras no se toque nada; y si se toca algo, ya no es ese
      // punto y borrarlo seria borrar otra cosa. Comparar por lo escrito es lo
      // unico que no puede equivocarse de punto.
      const int hueco = puntoQueCuadra();
      if (hueco < 0) {
        emit aviso(1, QStringLiteral("mov_punto_no_cuadra"), QString(), QString());
        return;
      }
      borrarPunto(hueco + 1);
    });
  f_botones->addWidget(meta_borrar_, 1);
  rej->addLayout(f_botones, 0, 9);

  puntos_ = new SinRueda();
  puntos_->setMinimumWidth(60);
  // CENTRADO. Un desplegable pinta lo elegido pegado a la izquierda y con este
  // ancho el nombre queda perdido en una esquina. La unica forma de moverlo es
  // darle una caja de texto propia, asi que se le da y se deja de solo lectura:
  // sigue siendo una lista, no se puede escribir en ella.
  puntos_->setEditable(true);
  puntos_->lineEdit()->setReadOnly(true);
  puntos_->lineEdit()->setAlignment(Qt::AlignCenter);
  puntos_->lineEdit()->setFocusPolicy(Qt::NoFocus);
  puntos_->lineEdit()->setContextMenuPolicy(Qt::NoContextMenu);
  rej->addWidget(puntos_, 1, 9);

  // `activated` y no `currentIndexChanged`: la lista se rehace sola al guardar
  // y al borrar, y con la segunda cada rehacer volcaria un punto a las casillas
  // sin que nadie lo haya pedido.
  connect(puntos_, QOverload<int>::of(&QComboBox::activated), this,
    [this](int i) {
      const int hueco = puntos_->itemData(i).toInt();
      if (hueco >= 0) {
        ponerPunto(hueco);
      }
    });

  meta_tomar_ = new QPushButton();
  connect(meta_tomar_, &QPushButton::clicked, this, [this]() {tomarActual();});
  rej->addWidget(meta_tomar_, 2, 9);

  // IR Y LIMPIAR, abajo y a lo ancho de la rejilla entera. Son las dos ordenes
  // que se dan sobre TODO lo que hay escrito arriba, no sobre una columna: la
  // derecha se queda con lo que va de los puntos guardados.
  meta_ir_ = new QPushButton();
  connect(meta_ir_, &QPushButton::clicked, this, [this]() {mandarMeta();});

  meta_clear_ = new QPushButton();
  connect(meta_clear_, &QPushButton::clicked, this, [this]() {
      for (auto * c : meta_pos_) {
        c->clear();
      }
      for (auto * c : meta_ori_) {
        c->clear();
      }
      meta_radio_->clear();
      meta_angulo_->clear();
      // La lista vuelve a su primera linea: dejarla senialando un punto cuyas
      // cifras acaban de borrarse diria que ese punto sigue cargado.
      puntos_->setCurrentIndex(0);
    });

  // LIMPIAR PRIMERO Y LOS DOS DEL MISMO ANCHO. Repartidos por columnas de la
  // rejilla salian dispares -- las columnas no miden lo mismo -- asi que van en
  // su propia fila, a mitades exactas. Y limpiar antes que ir, que es el orden
  // en el que se usan: se vacia lo de antes y luego se manda lo nuevo.
  auto * f_abajo = new QHBoxLayout();
  f_abajo->setSpacing(4);
  f_abajo->addWidget(meta_clear_, 1);
  f_abajo->addWidget(meta_ir_, 1);
  rej->addLayout(f_abajo, 3, 0, 1, 10);
}

void PestanaMovimiento::guardarPunto()
{
  // SE GUARDA LO QUE HAY EN LAS CASILLAS, no donde esta el brazo. Asi los dos
  // botones se componen -- "Tomar" y luego "+" guarda donde estas -- en vez de
  // hacer casi lo mismo, y ademas se puede guardar un punto corregido a mano o
  // uno parcial que nunca se ha visitado.
  int hueco = -1;
  for (int k = 0; k < kMaxPuntos; ++k) {
    if (!punto_[k].usado) {
      hueco = k;
      break;
    }
  }
  if (hueco < 0) {
    emit aviso(1, QStringLiteral("mov_max_puntos"), QString(), QString());
    return;
  }

  PuntoGuardado nuevo;
  for (int i = 0; i < 6; ++i) {
    QLineEdit * c = (i < 3) ? meta_pos_[i] : meta_ori_[i - 3];
    const QString crudo = c->text().trimmed();
    if (crudo.isEmpty()) {
      continue;              // en blanco se queda: el punto puede ser parcial
    }
    bool vale = false;
    const double leido = crudo.toDouble(&vale);
    if (!vale) {
      emit aviso(1, QStringLiteral("mov_punto_mal"), crudo, QString());
      return;
    }
    nuevo.tiene[i] = true;
    // La posicion, tal como se escribio: el espacio en el que significa eso se
    // guarda aparte. El angulo pasa a grados, que es la unidad en la que viaja
    // y la unica que no cambia al tocar el boton de grad/rad.
    nuevo.valor[i] = (i < 3) ? leido : unidades().aGrados(leido);
  }
  nuevo.espacio = espacio_meta_;
  bool alguno = false;
  for (int i = 0; i < 6; ++i) {
    alguno = alguno || nuevo.tiene[i];
  }
  if (!alguno) {
    emit aviso(1, QStringLiteral("mov_punto_vacio"), QString(), QString());
    return;
  }

  nuevo.usado = true;
  punto_[hueco] = nuevo;
  rehacerPuntos();
  emit aviso(0, QStringLiteral("mov_punto_guardado"),
    nombrePunto(hueco), QString());
}

void PestanaMovimiento::ponerPunto(int hueco)
{
  if (hueco < 0 || hueco >= kMaxPuntos || !punto_[hueco].usado) {
    return;
  }
  // Vuelca a las casillas y ya esta: desde ahi es una meta como cualquier otra,
  // que se puede corregir antes de pulsar Ir. Un punto que se ejecutara solo al
  // elegirlo moveria el brazo por abrir una lista.
  const PuntoGuardado & p = punto_[hueco];

  // Y VUELVE A SU ESPACIO. Sus cifras solo significan lo que se guardo desde
  // ahi; cargarlas en otro espacio serian los mismos numeros senalando otro
  // sitio, y nada en la pantalla lo diria. Se pide el cambio, no se da por
  // hecho: si el espacio no tiene cero puesto, mode_manager lo rechaza y el
  // motivo sale en el registro como con el selector de arriba.
  if (p.espacio != espacio_meta_) {
    espacio_pedido_ = p.espacio;
    punto_pedido_ = nombrePunto(hueco);
    esperas_espacio_ = 0;
    // IR SE APAGA HASTA QUE LA REFERENCIA CAMBIE. Entre pedirla y que llegue el
    // estado hay unas decimas, y en ese hueco las casillas ya tienen los numeros
    // del punto pero el espacio activo sigue siendo el otro: pulsar ahi mandaria
    // el brazo a sumarles un origen que no es el suyo, y se moveria a un sitio
    // que nadie pidio sin que nada avisara.
    meta_ir_->setEnabled(false);
    puente_->pedir(QStringLiteral("set_work_space"),
      p.espacio == 0 ? QStringLiteral("abs") : QString::number(p.espacio));
    emit aviso(0, QStringLiteral("mov_punto_espacio"), punto_pedido_,
      nombreEspacio(p.espacio));
  }

  for (int i = 0; i < 6; ++i) {
    QLineEdit * c = (i < 3) ? meta_pos_[i] : meta_ori_[i - 3];
    c->setText(escrita(p, i));
  }
}

QString PestanaMovimiento::escrita(const PuntoGuardado & p, int i) const
{
  // La UNICA forma de escribir una componente. La usa el volcado y la usa la
  // comparacion, y por eso comparar no puede fallar por un decimal: lo que se
  // compara es lo mismo que se escribio.
  if (!p.tiene[i]) {
    return QString();
  }
  return i < 3 ? QStringLiteral("%1").arg(p.valor[i], 0, 'f', 1)
               : unidades().formatear(p.valor[i]);
}

QString PestanaMovimiento::nombrePunto(int hueco)
{
  // En un solo sitio, porque el nombre sale en la lista y en cada linea del
  // registro: con dos formas de escribirlo, el dia que cambie una el operador
  // lee dos nombres distintos para el mismo punto.
  return T("mov_punto_nombre").arg(hueco + 1);
}

int PestanaMovimiento::puntoQueCuadra() const
{
  for (int k = 0; k < kMaxPuntos; ++k) {
    if (!punto_[k].usado || punto_[k].espacio != espacio_meta_) {
      // El espacio cuenta. Las mismas cifras en dos espacios distintos son dos
      // sitios distintos, y borrar el que no es seria borrar a ciegas.
      continue;
    }
    bool igual = true;
    for (int i = 0; i < 6 && igual; ++i) {
      const QLineEdit * c = (i < 3) ? meta_pos_[i] : meta_ori_[i - 3];
      igual = c->text().trimmed() == escrita(punto_[k], i);
    }
    if (igual) {
      return k;
    }
  }
  return -1;
}

void PestanaMovimiento::borrarPunto(int hueco)
{
  if (hueco == 0) {
    for (int k = 0; k < kMaxPuntos; ++k) {
      punto_[k] = PuntoGuardado();
    }
    rehacerPuntos();
    emit aviso(0, QStringLiteral("mov_puntos_borrados"), QString(), QString());
    return;
  }
  if (hueco < 1 || hueco > kMaxPuntos || !punto_[hueco - 1].usado) {
    emit aviso(1, QStringLiteral("mov_punto_no_hay"),
      nombrePunto(hueco - 1), QString());
    return;
  }
  punto_[hueco - 1] = PuntoGuardado();
  rehacerPuntos();
  emit aviso(0, QStringLiteral("mov_punto_borrado"),
    nombrePunto(hueco - 1), QString());
}

void PestanaMovimiento::rehacerPuntos()
{
  // EL HUECO ES EL NOMBRE. Borrar P3 lo deja libre y no renumera los demas: si
  // P4 pasara a llamarse P3, borrar uno cambiaria el nombre de todos los que
  // vienen detras y `/clear_point_4` borraria otra cosa que ayer.
  const QSignalBlocker b(puntos_);
  puntos_->clear();
  int hay = 0;
  for (int k = 0; k < kMaxPuntos; ++k) {
    hay += punto_[k].usado ? 1 : 0;
  }
  // Solo salen los huecos ocupados. Enseniar los diez y que ocho no lleven a
  // ninguna parte convertiria la lista en una pregunta -- cual de estos existe
  // -- en vez de una respuesta. Y cuando no hay ninguno lo dice, en vez de
  // invitar a abrir una lista vacia.
  puntos_->addItem(hay ? T("mov_punto_elegir") : T("mov_punto_ninguno"), -1);
  puntos_->setItemData(0, static_cast<int>(Qt::AlignCenter), Qt::TextAlignmentRole);
  for (int k = 0; k < kMaxPuntos; ++k) {
    if (punto_[k].usado) {
      puntos_->addItem(nombrePunto(k), k);
      // Y centrado tambien al desplegarla, o la lista abierta y la cerrada
      // ensenarian el mismo nombre en dos sitios distintos.
      puntos_->setItemData(puntos_->count() - 1,
        static_cast<int>(Qt::AlignCenter), Qt::TextAlignmentRole);
    }
  }
  puntos_->setCurrentIndex(0);
}

void PestanaMovimiento::tomarActual()
{
  // Partir de donde se esta. Es como se escribe una meta de verdad: se lleva
  // el brazo cerca a mano, se copia, y se corrige el numero que interese.
  if (!ultimo_tcp_.valida) {
    return;
  }
  // EN EL ESPACIO ELEGIDO, no en el de la base. Lo que se copia tiene que ser
  // lo que se esta leyendo arriba: si la pantalla dice 0 y el boton escribiese
  // 344, pulsar Ir mandaria el brazo a 344 mm de donde ya esta.
  const double xyz[3] = {ultimo_tcp_.x - origen_meta_[0],
    ultimo_tcp_.y - origen_meta_[1], ultimo_tcp_.z - origen_meta_[2]};
  for (int i = 0; i < 3; ++i) {
    meta_pos_[i]->setText(QStringLiteral("%1").arg(xyz[i], 0, 'f', 1));
  }
  const double rpy[3] = {ultimo_tcp_.rx, ultimo_tcp_.ry, ultimo_tcp_.rz};
  for (int i = 0; i < 3; ++i) {
    meta_ori_[i]->setText(unidades().formatear(rpy[i]));
  }
}

void PestanaMovimiento::mandarMeta()
{
  // LOS NUMEROS SE MANDAN COMO SE ESCRIBEN, y quien decide si valen es
  // input_router. Alli vive el unico validador de `move`, ya probado, y es el
  // que sabe decir que falla y por que; repetirlo aqui daria dos sitios donde
  // arreglar la misma regla y dos mensajes distintos para el mismo error.
  //
  // Los angulos son la excepcion, porque hay que pasarlos a grados antes de
  // salir: input_router habla en grados pase lo que pase. Si un angulo no se
  // deja leer va el texto crudo, para que el rechazo de abajo lo nombre en vez
  // de que aqui no ocurra nada.
  QStringList xyz;
  for (auto * c : meta_pos_) {
    xyz << c->text().trimmed();
  }
  QString arg = QStringLiteral("cart:") + xyz.join(QStringLiteral(","));

  // Los huecos vacios viajan vacios: es asi como se dice "esa no la pido", y
  // el que decide que hacer con ellos es motion_controller, que es el unico que
  // sabe como esta puesto el brazo ahora.
  QStringList rpy;
  bool alguno = false;
  for (auto * c : meta_ori_) {
    const QString crudo = c->text().trimmed();
    if (crudo.isEmpty()) {
      rpy << QString();
      continue;
    }
    alguno = true;
    bool vale = false;
    const double leido = crudo.toDouble(&vale);
    rpy << (vale
      ? QStringLiteral("%1").arg(unidades().aGrados(leido), 0, 'f', 4)
      : crudo);
  }
  if (alguno) {
    arg += QStringLiteral(";rpy:") + rpy.join(QStringLiteral(","));
  }
  if (meta_lin_->isChecked()) {
    arg += QStringLiteral(";lin");
  } else if (meta_circ_->isChecked()) {
    // El radio en mm y la ceja en la unidad de ahora, que input_router recibe
    // en grados como todo lo demas. Los dos con su signo: el del radio elige
    // arco menor o mayor y el del angulo cual de los dos centros.
    // Los dos en grados, que es como input_router los recibe. Sin numero se
    // manda un cero, que alli se rechaza diciendo el rango: mejor eso que
    // inventar un barrido que nadie escribio.
    bool hay_b = false;
    const double b = meta_radio_->text().trimmed().toDouble(&hay_b);
    bool hay_a = false;
    const double a = meta_angulo_->text().trimmed().toDouble(&hay_a);
    arg += QStringLiteral(";circ:%1,%2;%3")
      .arg(hay_b ? unidades().aGrados(b) : 0.0, 0, 'f', 4)
      .arg(hay_a ? unidades().aGrados(a) : 0.0, 0, 'f', 4)
      .arg(arco_horario_ ? QStringLiteral("cw") : QStringLiteral("ccw"));
  }
  puente_->pedir(QStringLiteral("move"), arg);
}

QPushButton * PestanaMovimiento::botonJunta(const QString & etiqueta,
  const QString & eje)
{
  auto * b = botonJog(etiqueta, eje);
  // Mas pequenos que los de la cruceta: son seis pares y ademas llevan casilla
  // al lado. La cruceta se pulsa mirando el brazo y necesita blanco grande;
  // estos se pulsan mirando la junta que se quiere colocar.
  b->setFixedSize(24, 24);
  return b;
}

QWidget * PestanaMovimiento::construirJuntas()
{
  // Esto NO es un lujo. Contra un tope articular la cinematica inversa no tiene
  // solucion vecina, se rechaza cada incremento cartesiano y el brazo parece
  // congelado sin motivo visible. Salir de ahi exige un movimiento articular, y
  // esta es la unica forma de pedirlo desde la pantalla.
  //
  // Una fila por terna, y dentro los tres grupos PEGADOS a su etiqueta: el
  // sobrante se lo queda un stretch al final, que es donde no separa nada que
  // deba ir junto.
  auto * w = new QWidget();
  auto * col = new QVBoxLayout(w);
  col->setContentsMargins(0, 0, 0, 0);
  col->setSpacing(4);

  // Tres por fila y CENTRADAS, con la casilla del angulo al lado de sus
  // botones. Los botones mueven un paso; la casilla dice ADONDE ir, que es lo
  // que hace falta cuando el numero se conoce -- una postura de un plano, un
  // cero de fabricante -- y contarlo a incrementos seria hacer la resta a mano.
  for (int terna = 0; terna < 2; ++terna) {
    auto * fila = new QHBoxLayout();
    fila->setSpacing(4);
    fila->addStretch(1);
    for (int k = 0; k < 3; ++k) {
      const int i = terna * 3 + k + 1;
      const QString eje = QStringLiteral("j%1").arg(i);
      if (k > 0) {
        fila->addWidget(rayaVertical());
      }
      auto * etiqueta = new QLabel(QStringLiteral("J%1").arg(i));
      etiqueta->setStyleSheet(QStringLiteral("color: #444; font-weight: bold;"));
      fila->addWidget(etiqueta);
      // El orden es + casilla −, con el angulo EN MEDIO de sus dos botones:
      // las tres cosas mueven la misma junta, y la casilla entre ellas las
      // agrupa sola sin necesidad de un recuadro.
      fila->addWidget(botonJunta(QStringLiteral("+"), QStringLiteral("+") + eje));

      auto * casilla = new QLineEdit();
      casilla->setFixedWidth(48);
      casilla->setAlignment(Qt::AlignRight);
      casilla->setPlaceholderText(unidades().nombre());
      juntas_casilla_.push_back(casilla);
      casilla->setToolTip(T("junta_ayuda"));
      // Al pulsar Enter. No hay boton: uno mas por junta serian seis botones
      // que no dicen nada que la tecla no diga ya. Y se limpia despues, para
      // que un numero viejo no parezca la posicion actual de la junta.
      connect(casilla, &QLineEdit::returnPressed, this, [this, casilla, i]() {
          const QString v = casilla->text().trimmed();
          if (v.isEmpty()) {
            return;
          }
          bool vale = false;
          const double leido = v.toDouble(&vale);
          if (!vale) {
            return;
          }
          puente_->pedir(QStringLiteral("joint"),
            QStringLiteral("j%1:%2").arg(i).arg(unidades().aGrados(leido)));
          casilla->clear();
        });
      fila->addWidget(casilla);
      fila->addWidget(botonJunta(QStringLiteral("−"), QStringLiteral("-") + eje));
    }
    fila->addStretch(1);
    col->addLayout(fila);
  }
  return w;
}

void PestanaMovimiento::mandarPaso()
{
  puente_->pedir(QStringLiteral("set_jog_step"),
    QStringLiteral("%1").arg(paso_mm_valor_));
  // El router habla en grados, siempre. La unidad es cosa de la pantalla.
  puente_->pedir(QStringLiteral("set_jog_step"),
    QStringLiteral("deg:%1").arg(paso_deg_grados_));
}

void PestanaMovimiento::escalarPaso(double factor)
{
  // Con una lista, multiplicar por diez es SALTAR al valor listado mas cercano
  // al resultado, no escribir el resultado: la lista es la lista, y un valor
  // que no esta en ella no se puede dar. En los extremos se queda donde esta.
  auto saltar = [factor](SinRueda * caja, const std::vector<double> & lista,
      double actual) {
      if (lista.empty()) {
        return;
      }
      const double buscado = actual * factor;
      int mejor = 0;
      double dist = std::abs(lista[0] - buscado);
      for (std::size_t k = 1; k < lista.size(); ++k) {
        const double d = std::abs(lista[k] - buscado);
        if (d < dist) {
          dist = d;
          mejor = static_cast<int>(k);
        }
      }
      caja->setCurrentIndex(mejor);
    };
  // SOLO EL LINEAL. Multiplicar por diez un angulo no significa lo mismo -- de
  // 5 a 50 grados hay medio giro de muneca -- y ademas la lista angular acaba
  // en 90, asi que el ×10 se pasaba de largo casi siempre. Los multiplicadores
  // viven pegados al paso en milimetros por eso.
  saltar(paso_mm_, pasos_mm_, paso_mm_valor_);
}

void PestanaMovimiento::rehacerPasos()
{
  // La lista angular se ensena en la unidad que este puesta, pero los valores
  // que la definen son SIEMPRE grados: son pasos de maquina y no cambian
  // porque cambie como se leen.
  {
    const QSignalBlocker b(paso_mm_);
    const double antes = paso_mm_valor_;
    paso_mm_->clear();
    for (double v : pasos_mm_) {
      paso_mm_->addItem(QStringLiteral("%1 mm").arg(v, 0, 'g', 4));
    }
    for (std::size_t k = 0; k < pasos_mm_.size(); ++k) {
      if (pasos_mm_[k] == antes) {
        paso_mm_->setCurrentIndex(static_cast<int>(k));
      }
    }
  }
  {
    const QSignalBlocker b(paso_deg_);
    const double antes = paso_deg_grados_;
    paso_deg_->clear();
    for (double v : pasos_deg_) {
      paso_deg_->addItem(unidades().formatear(v) + unidades().sufijo());
    }
    for (std::size_t k = 0; k < pasos_deg_.size(); ++k) {
      if (pasos_deg_[k] == antes) {
        paso_deg_->setCurrentIndex(static_cast<int>(k));
      }
    }
  }
}

void PestanaMovimiento::ponerTcp(const LecturaTcp & tcp)
{
  ultimo_tcp_ = tcp;
  coords_->ponerTcp(tcp);
}

void PestanaMovimiento::ponerJuntas(const LecturaJuntas & juntas)
{
  coords_->ponerJuntas(juntas);
}

void PestanaMovimiento::actualizar(const barc_interfaces::msg::SystemState & estado)
{
  modo_->actualizar(estado);
  coords_->actualizar(estado);
  // El origen del espacio activo, para el boton de tomar la actual. La lectura
  // llega en crudo desde la base y quien la pasa al espacio elegido es quien la
  // ensena; copiar el numero de la pantalla exige hacer aqui la misma resta.
  origen_meta_[0] = estado.work_origin[0] * 1000.0;
  origen_meta_[1] = estado.work_origin[1] * 1000.0;
  origen_meta_[2] = estado.work_origin[2] * 1000.0;
  espacio_meta_ = static_cast<int>(estado.active_work_space);
  origen_puesto_meta_ = estado.work_origin_set;

  // EL CAMBIO DE REFERENCIA SE CONFIRMA, no se da por hecho. Al cargar un punto
  // se PIDE su espacio, y quien decide es mode_manager: si ese espacio no tiene
  // cero puesto lo rechaza. Anunciar el cambio al pedirlo diria que paso algo
  // que quiza no paso, y las casillas se quedarian con numeros de otra
  // referencia sin que nada lo dijera.
  if (espacio_pedido_ >= 0) {
    if (espacio_meta_ == espacio_pedido_) {
      // Y SI ESE ESPACIO NO TIENE CERO, se dice aqui. mode_manager acepta el
      // cambio de todas formas -- medido: deja active_work_space puesto y
      // work_origin_set en falso -- asi que la referencia si cambia, pero las
      // cifras del punto se miden desde un origen que no existe e `Ir` acabara
      // rechazado abajo. Enterarse al cargar y no al pulsar es la diferencia
      // entre corregirlo y no entender por que no se mueve.
      if (origen_puesto_meta_) {
        emit aviso(0, QStringLiteral("mov_espacio_puesto"),
          nombreEspacio(espacio_meta_), QString());
      } else {
        emit aviso(1, QStringLiteral("mov_espacio_sin_cero"),
          nombreEspacio(espacio_meta_), QString());
      }
      espacio_pedido_ = -1;
      meta_ir_->setEnabled(true);
    } else if (++esperas_espacio_ > 20) {
      // Dos segundos largos a la cadencia del estado. Pasado eso no es que
      // tarde: es que no va a pasar.
      emit aviso(1, QStringLiteral("mov_espacio_no"), punto_pedido_,
        nombreEspacio(espacio_pedido_));
      espacio_pedido_ = -1;
      // Se vuelve a encender aunque no haya cambiado: el aviso ya dijo que las
      // casillas no son de esta referencia, y dejar el boton muerto para
      // siempre seria peor que dejar decidir a quien lo lee.
      meta_ir_->setEnabled(true);
    }
  }

}

void PestanaMovimiento::retraducir()
{
  modo_->retraducir();
  coords_->retraducir();
  rehacerPasos();
  for (auto * c : juntas_casilla_) {
    c->setPlaceholderText(unidades().nombre());
    c->setToolTip(T("junta_ayuda"));
  }
  unidad_->setText(unidades().nombre());
  unidad_->setToolTip(T("mov_unidad_ayuda"));

  g_jog_->setTitle(T("grupo_jog"));
  g_metas_->setTitle(T("grupo_metas"));
  e_paso_->setText(T("mov_paso"));
  home_pad_->setToolTip(T("home_ayuda"));
  meta_ptp_->setText(T("mov_ptp"));
  meta_lin_->setText(T("mov_lin"));
  meta_circ_->setText(T("mov_circ"));
  meta_ptp_->setToolTip(T("mov_camino_ayuda"));
  meta_lin_->setToolTip(T("mov_camino_ayuda"));
  meta_circ_->setToolTip(T("mov_camino_ayuda"));
  for (QWidget * c : {static_cast<QWidget *>(meta_circ_),
      static_cast<QWidget *>(meta_radio_), static_cast<QWidget *>(meta_angulo_),
      static_cast<QWidget *>(e_circ_r_), static_cast<QWidget *>(e_circ_a_),
      static_cast<QWidget *>(meta_giro_)})
  {
    c->setToolTip(T("mov_circ_congelado"));
  }
  meta_angulo_->setPlaceholderText(unidades().nombre());
  meta_radio_->setPlaceholderText(unidades().nombre());
  meta_giro_->setText(arco_horario_ ? QStringLiteral("CW") : QStringLiteral("CCW"));
  meta_guardar_->setText(T("mov_anadir"));
  meta_guardar_->setToolTip(T("mov_guardar_ayuda"));
  meta_borrar_->setText(T("mov_borrar"));
  meta_borrar_->setToolTip(T("mov_borrar_ayuda"));
  puntos_->setToolTip(T("mov_puntos_ayuda"));
  rehacerPuntos();
  meta_tomar_->setText(T("mov_tomar"));
  meta_tomar_->setToolTip(T("mov_tomar_ayuda"));
  meta_ir_->setText(T("mov_ir"));
  meta_clear_->setText(T("mov_limpiar"));
  meta_clear_->setToolTip(T("mov_limpiar_ayuda"));
  // La unidad va de pista dentro de la casilla. Al lado no cabe: la columna del
  // medio comparte fila con el camino y con los puntos.
  for (auto * c : meta_pos_) {
    c->setPlaceholderText(QStringLiteral("mm"));
    c->setToolTip(T("mov_orientacion_ayuda"));
  }
  for (auto * c : meta_ori_) {
    c->setPlaceholderText(unidades().nombre());
    c->setToolTip(T("mov_orientacion_ayuda"));
  }
  por10_->setToolTip(T("mov_paso_ayuda"));
  entre10_->setToolTip(T("mov_paso_ayuda"));
}

// ------------------------------------------------------------------ vacias
PestanaVacia::PestanaVacia(const char * clave_titulo)
: clave_titulo_(clave_titulo)
{
  auto * col = new QVBoxLayout(this);
  texto_ = new QLabel();
  texto_->setAlignment(Qt::AlignCenter);
  texto_->setWordWrap(true);
  texto_->setStyleSheet(QStringLiteral("color: #888;"));
  col->addStretch(1);
  col->addWidget(texto_);
  col->addStretch(2);
  retraducir();
}

void PestanaVacia::retraducir()
{
  texto_->setText(QStringLiteral("%1\n\n%2")
    .arg(T(clave_titulo_), T("pestana_pendiente")));
}

}  // namespace barc_gui
