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

// // El stick del jog: un vector en el plano, apuntado con el raton.
// //
// // Es lo que las flechas no pueden dar. La cruceta ofrece ocho direcciones --
// // cuatro rectas y cuatro esquinas -- y hay infinitas; aqui se senala la que sea
// // arrastrando, y sale un solo JogStep con sus componentes.
// //
// // SIGUE SIENDO UNA DISTANCIA, no una velocidad. Un stick de verdad manda
// // mientras se mantiene, y esta ventana lleva desde el principio con la regla de
// // que un boton es un incremento: quien mira el brazo tiene que saber cuanto se
// // va a mover ANTES de soltar. Por eso el movimiento sale al soltar y no
// // mientras se arrastra, y por eso el modulo son dos escalones y no un continuo.
// //
// // EL PLANO NO SE ELIGE AQUI. Lo dice el desplegable de al lado y esto solo lo
// // refleja: si el mismo gesto sirviera para apuntar y para cambiar de plano, no
// // habria forma de arrastrar sin arriesgarse a cambiarlo.
// //
// // Antecesor del stick del mando: el dia que el mando entre, la conversion de
// // "hacia donde y cuanto" a JogStep ya esta resuelta y probada aqui.
//
// #ifndef BARC_GUI__STICK_HPP_
// #define BARC_GUI__STICK_HPP_
//
// #include <QPointF>
// #include <QWidget>
//
// namespace barc_gui
// {
//
// /// Un vector en el plano elegido, apuntado arrastrando.
// class Stick : public QWidget
// {
//   Q_OBJECT
//
// public:
//   /// El par de ejes que mueve. El primero es el horizontal de la pantalla.
//   enum class Plano
//   {
//     XY = 0,
//     XZ = 1,
//     YZ = 2,
//   };
//
//   /// El lado, para que quien lo coloca pueda cuadrar lo que va debajo.
//   static constexpr int kLado = 52;
//
//   explicit Stick(QWidget * padre = nullptr);
//
//   Plano plano() const {return plano_;}
//   /// Lo llama el desplegable. No emite nada: quien lo cambia ya lo sabe.
//   void setPlano(Plano p);
//   /// Las dos letras del plano de ahora, "XY" / "XZ" / "YZ".
//   const char * ejes() const;
//
// signals:
//   /// Un incremento repartido en los tres ejes, en FRACCIONES DEL PASO.
//   /**
//    * No sale en milimetros a proposito. El stick no sabe cual es el paso
//    * elegido, y no deberia: si lo supiera habria dos sitios donde vive esa cifra
//    * -- el selector y esto -- y bastaria olvidarse de uno para que el stick y
//    * las flechas de al lado movieran distinto con el mismo aspecto. Quien
//    * conecta multiplica.
//    *
//    * El modulo es 0.5 o 1.0 segun el anillo; las componentes salen del angulo.
//    */
//   void pedido(double fx, double fy, double fz);
//
// protected:
//   void mousePressEvent(QMouseEvent * evento) override;
//   void mouseMoveEvent(QMouseEvent * evento) override;
//   void mouseReleaseEvent(QMouseEvent * evento) override;
//   void paintEvent(QPaintEvent * evento) override;
//
// private:
//   /// Cuantos ejes -- 0 X, 1 Y, 2 Z -- son el horizontal y el vertical.
//   void ejesDelPlano(int * horizontal, int * vertical) const;
//
//   Plano plano_ {Plano::XY};
//   bool arrastrando_ {false};
//   /// Donde esta el dedo, en pixeles y desde el centro. Solo vale arrastrando.
//   QPointF punta_;
// };
//
// }  // namespace barc_gui
//
// #endif  // BARC_GUI__STICK_HPP_
//
