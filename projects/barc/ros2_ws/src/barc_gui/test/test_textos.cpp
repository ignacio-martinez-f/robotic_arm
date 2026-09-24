// La tabla de textos, y lo que el cambio de lenguaje pudo romper al portarla.
//
// Estas comprobaciones existian en Python (test_i18n.py, seccion 1) y aqui
// vigilan ademas lo que SOLO puede fallar en C++: la conversion de huecos por
// nombre a huecos por posicion. Un `{que}` mal convertido no revienta al
// compilar; revienta al sustituir, en un idioma, delante de quien lo eligio.

#include <gtest/gtest.h>

#include <QCoreApplication>

#include "barc_gui/textos.hpp"

using barc_gui::Idioma;
using barc_gui::T;

TEST(Textos, la_tabla_esta_completa)
{
  auto problemas = barc_gui::comprobar();
  for (const auto & p : problemas) {
    ADD_FAILURE() << p;
  }
  EXPECT_TRUE(problemas.empty());
}

TEST(Textos, no_se_perdio_ninguna_al_portar)
{
  // No es la cuenta de Python: la ventana ya no dice las mismas cosas. Al
  // portar quedaron 17 claves que no usaba nadie -- restos de cuando RViz iba
  // en su propia ventana, y de un selector de referencia que resulto ser el
  // marco con otro nombre -- y se quitaron. Una tabla con coord_cart Y
  // sist_cartesiano es la que hace que alguien elija la que ya no se lee.
  //
  // Si esto baja, algo se quedo por el camino; si sube, se anadio a proposito
  // y toca actualizar el numero.
  //
  // 2026-09-22: 225. El panel de enlace de la maqueta trajo 33 claves (los dos
  // modos nuevos, las dos filas del selector, las fases del enlace, el rotulo
  // de la vista) y se fue enlace_como_real, que el puerto parte en USB y WiFi.
  //
  // 2026-09-23: 229. El rotulo de la vista pasa a decir una cosa por fase
  // (D16.5): conectando, sin enlace, cerrando y sin respuesta, ademas del de
  // sin puerto que ya estaba.
  //
  // 2026-09-23: 240. El banner en ALARMA dice la causa por su nombre (E-26):
  // un nombre corto por cada una de las nueve causas, el formato del banner
  // con nombre y el tooltip con el numero.
  //
  // 2026-09-23: 246. El tooltip de Abrir/Cerrar va por ramal (E-25): sin
  // sistema, sin modo elegido, pedido en vuelo, cerrando, cerrar mientras
  // conecta y cerrar con un movimiento en curso.
  //
  // 243: the window has no jog stick, so its three keys are not in the table.
  EXPECT_EQ(barc_gui::tabla().size(), 243u);
}

TEST(Textos, cambiar_de_idioma_cambia_el_texto)
{
  barc_gui::t().cambiar(Idioma::ES);
  const QString es = T("grupo_modo");
  barc_gui::t().cambiar(Idioma::EN);
  const QString en = T("grupo_modo");
  EXPECT_NE(es, en);
  EXPECT_EQ(es, QStringLiteral("Modo"));
  EXPECT_EQ(en, QStringLiteral("Mode"));
  barc_gui::t().cambiar(Idioma::ES);
}

TEST(Textos, un_nombre_no_se_traduce)
{
  // BARC es un nombre: un nombre traducido es otro nombre.
  barc_gui::t().cambiar(Idioma::ES);
  const QString es = T("titulo_sim");
  barc_gui::t().cambiar(Idioma::EN);
  EXPECT_EQ(es, T("titulo_sim"));
  EXPECT_EQ(es, QStringLiteral("BARC Sim"));
  barc_gui::t().cambiar(Idioma::ES);
}

TEST(Textos, una_clave_que_falta_se_ve)
{
  // Se pinta como <clave?> a proposito: una etiqueta vacia es un hueco que
  // nadie nota hasta que pregunta para que sirve.
  EXPECT_EQ(T("no_existe_esta"), QStringLiteral("<no_existe_esta?>"));
}

TEST(Textos, los_huecos_se_rellenan_por_posicion)
{
  // Aqui es donde muerde el cambio de lenguaje: en Python era `{que}` y aqui
  // es %1. Si la conversion hubiera dejado el nombre, esto saldria literal.
  barc_gui::t().cambiar(Idioma::ES);
  const QString linea = T("permitido").arg(QStringLiteral("jog, metas"));
  EXPECT_EQ(linea, QStringLiteral("Permitido ahora mismo: jog, metas"));
  EXPECT_FALSE(linea.contains('{'));
  EXPECT_FALSE(linea.contains('%'));
}

TEST(Textos, dos_huecos_van_en_su_orden)
{
  barc_gui::t().cambiar(Idioma::ES);
  const QString linea = T("log_rechazo")
    .arg(QStringLiteral("jog"))
    .arg(QStringLiteral("no permitido"));
  EXPECT_EQ(linea, QStringLiteral("jog: no permitido"));
}

TEST(Textos, un_idioma_inventado_no_cambia_nada)
{
  barc_gui::t().cambiar(Idioma::ES);
  EXPECT_FALSE(barc_gui::t().cambiar(QStringLiteral("klingon")));
  EXPECT_EQ(barc_gui::t().idioma(), Idioma::ES);
}

TEST(Textos, cambiar_al_mismo_idioma_no_es_un_cambio)
{
  // La ventana repinta cuando esto devuelve true; devolver true siempre
  // repintaria de mas en cada pulsacion del menu.
  barc_gui::t().cambiar(Idioma::ES);
  EXPECT_FALSE(barc_gui::t().cambiar(QStringLiteral("es")));
  EXPECT_TRUE(barc_gui::t().cambiar(QStringLiteral("en")));
  barc_gui::t().cambiar(Idioma::ES);
}

int main(int argc, char ** argv)
{
  // QStringLiteral y las expresiones regulares de Qt no necesitan una
  // aplicacion, pero tenerla evita sorpresas si mas adelante se prueba algo que
  // si la necesite.
  QCoreApplication app(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
