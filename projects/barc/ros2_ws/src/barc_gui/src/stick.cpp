// CONGELADO 2026-08-30, como las coordenadas cilindricas y esfericas.
//
// QUE ERA. Un stick para el jog: se arrastraba con el raton y salia un vector
// en el plano elegido -- una direccion cualquiera, no las ocho de la cruceta --
// con el modulo en dos escalones, medio paso y un paso. Debajo iba `jog vec:`
// de input_router, que manda las componentes en UN SOLO JogStep (congelado
// tambien, y por lo mismo).
//
// POR QUE SE PARA. Costaba mas de lo que daba en esta fase. El pad ya llega a
// cualquier punto encadenando pasos, y lo que el stick anadia -- apuntar una
// direccion libre -- solo se aprovecha de verdad con un mando en la mano, que
// es cuando el gesto es natural. Con el raton es un rodeo para algo que dos
// pulsaciones ya hacen.
//
// PARA QUE SIGUE AQUI. Cuando entre el mando, sus sticks piden exactamente
// esto: convertir "hacia donde y cuanto" en un JogStep. La conversion esta
// hecha y probada contra el brazo -- el angulo, la y de la pantalla invertida,
// el reparto por plano, los dos escalones -- y el sitio donde volvera a hacer
// falta es el mapeo del mando, no esta ventana. Descongelar es sacar los
// comentarios y devolver los dos ficheros al CMakeLists.
//
// LO QUE NO VOLVERA IGUAL: el plano se elegia aqui dentro pulsando el centro, y
// eso estaba al reves -- el stick debe REFLEJAR el plano, no elegirlo. Si vuelve
// como widget, el plano lo dice algo de fuera.

// #include "barc_gui/stick.hpp"
//
// #include <algorithm>
// #include <cmath>
//
// #include <QMouseEvent>
// #include <QPainter>
//
// #include "barc_gui/colores.hpp"
//
// namespace barc_gui
// {
//
// namespace
// {
// // Los dos escalones, como FRACCION del paso elegido, no en milimetros. Quien
// // recibe la senal multiplica por lo que diga el selector: el stick no puede
// // tener su propia escala sin que las flechas de al lado, que van al mismo
// // sitio, se muevan otra cantidad con el mismo aspecto.
// //
// // Dos y no tres. Un tercero mas fino pintaria precision que la maquina no
// // tiene: con el paso por defecto de 1 mm el anillo corto son 0.5 mm, y el
// // micropaso de J1 -- la junta de menor reduccion y mayor palanca -- ya mueve la
// // punta 0.45 mm. Ver el README de arm_description.
// constexpr double kCorto = 0.5;
// constexpr double kLargo = 1.0;
//
// // Radios como fraccion del LADO del widget, no del radio: el borde cae en 0.5,
// // asi que todo esto vive por debajo de esa cifra.
// constexpr double kMuerta = 0.16;   // soltar aqui dentro no mueve nada
// constexpr double kAnillo = 0.32;   // hasta aqui, medio paso
// constexpr double kBorde = 0.47;    // el circulo de fuera
// }  // namespace
//
// Stick::Stick(QWidget * padre)
// : QWidget(padre)
// {
//   setFixedSize(kLado, kLado);
//   setCursor(Qt::CrossCursor);
// }
//
// void Stick::setPlano(Plano p)
// {
//   if (plano_ == p) {
//     return;
//   }
//   plano_ = p;
//   update();
// }
//
// const char * Stick::ejes() const
// {
//   switch (plano_) {
//     case Plano::XZ: return "XZ";
//     case Plano::YZ: return "YZ";
//     default: return "XY";
//   }
// }
//
// void Stick::ejesDelPlano(int * horizontal, int * vertical) const
// {
//   switch (plano_) {
//     case Plano::XZ: *horizontal = 0; *vertical = 2; break;
//     case Plano::YZ: *horizontal = 1; *vertical = 2; break;
//     default:        *horizontal = 0; *vertical = 1; break;
//   }
// }
//
// void Stick::mousePressEvent(QMouseEvent * evento)
// {
//   arrastrando_ = true;
//   punta_ = evento->pos() - QPointF(width() / 2.0, height() / 2.0);
//   update();
// }
//
// void Stick::mouseMoveEvent(QMouseEvent * evento)
// {
//   if (!arrastrando_) {
//     return;
//   }
//   // La punta puede salirse del widget y se sigue haciendo caso: Qt manda los
//   // movimientos hasta que se suelta. Es lo que permite apuntar fino en un
//   // widget pequeno -- se arrastra lejos y el angulo se afina solo.
//   punta_ = evento->pos() - QPointF(width() / 2.0, height() / 2.0);
//   update();
// }
//
// void Stick::mouseReleaseEvent(QMouseEvent * evento)
// {
//   if (!arrastrando_) {
//     return;
//   }
//   arrastrando_ = false;
//   punta_ = evento->pos() - QPointF(width() / 2.0, height() / 2.0);
//   const double lado = std::min(width(), height());
//   const double r = std::hypot(punta_.x(), punta_.y()) / lado;
//   punta_ = QPointF();
//   update();
//
//   // SOLTAR EN EL CENTRO NO MUEVE. Es la unica forma de arrepentirse a mitad de
//   // un arrastre, y sin ella cualquier roce con el raton seria un movimiento.
//   if (r < kMuerta) {
//     return;
//   }
//
//   // El modulo sale del anillo y no del radio exacto: un stick continuo pediria
//   // una resolucion que el brazo no tiene y ademas dejaria de saberse cuanto se
//   // va a mover antes de soltar.
//   const double frac = (r < kAnillo) ? kCorto : kLargo;
//   // La y de la pantalla crece hacia abajo y la del brazo hacia arriba.
//   const double angulo = std::atan2(-(evento->pos().y() - height() / 2.0),
//       evento->pos().x() - width() / 2.0);
//
//   int h = 0;
//   int v = 1;
//   ejesDelPlano(&h, &v);
//   double comp[3] = {0.0, 0.0, 0.0};
//   comp[h] = frac * std::cos(angulo);
//   comp[v] = frac * std::sin(angulo);
//   emit pedido(comp[0], comp[1], comp[2]);
// }
//
// void Stick::paintEvent(QPaintEvent *)
// {
//   QPainter p(this);
//   p.setRenderHint(QPainter::Antialiasing, true);
//   const QPointF centro(width() / 2.0, height() / 2.0);
//   const double lado = std::min(width(), height());
//
//   // Los tres circulos: el borde, el anillo donde cambia el escalon y la zona
//   // muerta. Se dibujan porque los tres significan algo distinto al soltar, y
//   // uno liso no dejaria adivinar donde deja de ser medio paso.
//   p.setPen(QPen(QColor(0xbb, 0xbb, 0xbb), 1.0));
//   p.setBrush(QColor(0xfa, 0xfa, 0xfa));
//   p.drawEllipse(centro, lado * kBorde, lado * kBorde);
//
//   p.setPen(QPen(QColor(0xcc, 0xcc, 0xcc), 1.0, Qt::DashLine));
//   p.setBrush(Qt::NoBrush);
//   p.drawEllipse(centro, lado * kAnillo, lado * kAnillo);
//
//   p.setPen(QPen(QColor(0xaa, 0xaa, 0xaa), 1.0));
//   p.setBrush(QColor(0xec, 0xec, 0xec));
//   p.drawEllipse(centro, lado * kMuerta, lado * kMuerta);
//
//   // Que ejes son el horizontal y el vertical, cada letra de su color y en su
//   // extremo POSITIVO. Es lo unico que dice el stick del plano: elegirlo es
//   // cosa del desplegable, ensenarlo es cosa de aqui.
//   int h = 0;
//   int v = 1;
//   ejesDelPlano(&h, &v);
//   QFont f = p.font();
//   f.setBold(true);
//   f.setPointSize(7);
//   p.setFont(f);
//   p.setPen(QColor(QString::fromLatin1(kColorEje[h])));
//   p.drawText(QRectF(width() - 14.0, centro.y() - 7.0, 12.0, 14.0),
//     Qt::AlignCenter, QStringLiteral("XYZ").mid(h, 1));
//   p.setPen(QColor(QString::fromLatin1(kColorEje[v])));
//   p.drawText(QRectF(centro.x() - 7.0, 1.0, 14.0, 13.0),
//     Qt::AlignCenter, QStringLiteral("XYZ").mid(v, 1));
//
//   // El puno, donde este el dedo. Se recorta al borde para que no se escape del
//   // dibujo, pero el angulo que cuenta es el de fuera: por eso se puede arrastrar
//   // lejos y seguir apuntando.
//   QPointF puno(0.0, 0.0);
//   if (arrastrando_) {
//     const double r = std::hypot(punta_.x(), punta_.y());
//     const double tope = lado * kBorde - 5.0;
//     puno = (r > tope && r > 0.0) ? punta_ * (tope / r) : punta_;
//     p.setPen(QPen(QColor(0x88, 0x88, 0x88), 2.0));
//     p.drawLine(centro, centro + puno);
//   }
//   p.setPen(QPen(QColor(0x66, 0x66, 0x66), 1.0));
//   p.setBrush(QColor(0xd0, 0xd0, 0xd0));
//   p.drawEllipse(centro + puno, 5.0, 5.0);
// }
//
// }  // namespace barc_gui
//
