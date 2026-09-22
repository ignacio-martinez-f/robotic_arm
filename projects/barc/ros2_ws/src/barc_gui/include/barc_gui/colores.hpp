// Los colores de los tres ejes, en un solo sitio.
//
// Son los mismos con los que RViz pinta la terna: el operador mira el brazo y
// luego la pantalla, y si la X es roja en la vista 3D y negra en el panel tiene
// que traducir en la cabeza cada vez. Viven aqui, y no en el panel que primero
// los necesito, porque ya son tres los sitios que los usan -- las coordenadas,
// la cruceta y el stick -- y tres copias de un color son tres oportunidades de
// que una se quede atras.

#ifndef BARC_GUI__COLORES_HPP_
#define BARC_GUI__COLORES_HPP_

namespace barc_gui
{

/// X, Y, Z. En el orden de siempre, para poder indexar con el numero de eje.
inline const char * const kColorEje[3] = {"#c0392b", "#27823b", "#2b6cb0"};

}  // namespace barc_gui

#endif  // BARC_GUI__COLORES_HPP_
