// Que la tabla de textos y el codigo digan lo mismo.
//
// POR QUE EXISTE ESTA PRUEBA. La ventana pinto `<lienzo_aparte?>` en el hueco
// de la vista 3D durante dias: se pedia una clave que no estaba en la tabla.
// No dio error al compilar -- una clave es una cadena -- y no dio error al
// ejecutar, porque el traductor devuelve `<clave?>` a proposito para que un
// hueco se vea en vez de quedarse en blanco. Solo se veia mirando la pantalla,
// y nadie la miraba con lupa.
//
// Las otras pruebas comprueban que la tabla sea COHERENTE consigo misma: que
// las dos lenguas esten, que los huecos cuadren. Ninguna comprobaba que exista
// lo que el codigo PIDE, que es otra cosa.
//
// Lee las fuentes de verdad, no una copia: CMake le pasa el directorio. Si
// alguien anade un fichero, entra solo.

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "barc_gui/textos.hpp"

namespace
{

/// Claves que estan en la tabla y que NADIE cita, a proposito.
/**
 * No es una lista de excepciones para acallar la prueba: es la declaracion de
 * que se guardan y por que. Si una clave deja de usarse y no esta aqui, la
 * prueba falla y hay que decidir -- borrarla o anotarla. Asi la tabla no se
 * llena de restos, que es como acaba habiendo dos claves para lo mismo y
 * alguien eligiendo la que ya no se lee.
 */
const std::set<std::string> & guardadas()
{
  static const std::set<std::string> kGuardadas = {
    // La etiqueta del selector de sistema de coordenadas, congelado con las
    // cilindricas y esfericas.
    "mov_sistema",
    // El punto ensenado salio de Metas (2026-08-31): un punto que alguien
    // ensenó se elige de una lista y eso es la pestana de Rutas, no escribir
    // "ruta/punto" a mano. Sus textos vuelven con ella.
    "mov_ensenado", "mov_punto_pista",
    // El arco, congelado (2026-08-31) hasta despues de la entrega. Sus textos
    // se quedan porque el apartado vuelve entero: la geometria esta hecha y
    // probada, lo que falta es la postura de reposo en singularidad.
    "mov_circ_barrido_ayuda", "mov_circ_alfa_ayuda", "mov_circ_giro_ayuda",
    // El stick del jog, congelado (2026-08-30) a la espera del mando. Ver la
    // cabecera de stick.hpp: sus textos ya estan hechos para cuando vuelva.
    "stick_ayuda", "stick_plano", "stick_plano_ayuda",
    // La etiqueta corta del selector de puerto (2026-09-22). La primera fila
    // del panel de enlace dice "Conectar por:" para no chocar con el recuadro
    // Modo (D14); "Puerto:" se guarda para la esquina o un resumen del puerto
    // puesto, que la maqueta dejo sin decidir.
    "puerto_etiqueta",
  };
  return kGuardadas;
}

/// El texto del fichero sin comentarios.
/**
 * Hace falta: la cabecera de textos.hpp documenta el uso con un `T(clave)` de
 * ejemplo, y sin quitar comentarios la prueba lo tomaria por una clave de
 * verdad y fallaria por algo que no existe.
 *
 * No entiende de cadenas: un `//` DENTRO de una cadena se comeria el resto de
 * la linea. Hoy no hay ninguna, y si la hubiera el sintoma seria una clave que
 * la prueba deja de ver, no un falso fallo.
 */
std::string sinComentarios(std::string s)
{
  static const std::regex bloque(R"(/\*[\s\S]*?\*/)");
  s = std::regex_replace(s, bloque, "");
  std::string fuera;
  std::istringstream flujo(s);
  std::string linea;
  while (std::getline(flujo, linea)) {
    const auto p = linea.find("//");
    fuera += (p == std::string::npos ? linea : linea.substr(0, p));
    fuera += '\n';
  }
  return fuera;
}

std::string leer(const std::filesystem::path & ruta)
{
  std::ifstream f(ruta);
  std::stringstream b;
  b << f.rdbuf();
  return b.str();
}

/// El programa: las fuentes menos la tabla, que es contra lo que se comparan.
/**
 * Las PRUEBAS no cuentan, y no por descuido. test_textos.cpp pide a proposito
 * una clave que no existe -- comprueba que se pinte como <clave?> en vez de
 * dejar un hueco -- y contarla aqui haria fallar a esta por lo que aquella
 * verifica. Y al reves: una clave que solo cita una prueba tampoco esta en
 * uso, asi que dejarla fuera vale para las dos direcciones.
 */
std::vector<std::filesystem::path> fuentes()
{
  std::vector<std::filesystem::path> fuera;
  const std::filesystem::path raiz(DIRECTORIO_FUENTE);
  for (const char * sub : {"src", "include/barc_gui"}) {
    const auto dir = raiz / sub;
    if (!std::filesystem::exists(dir)) {
      continue;
    }
    for (const auto & e : std::filesystem::directory_iterator(dir)) {
      const auto n = e.path().filename().string();
      if (n == "textos.cpp") {
        continue;
      }
      const auto ext = e.path().extension().string();
      if (ext == ".cpp" || ext == ".hpp") {
        fuera.push_back(e.path());
      }
    }
  }
  std::sort(fuera.begin(), fuera.end());
  return fuera;
}

}  // namespace

TEST(Claves, no_se_pide_ninguna_que_no_exista)
{
  // Lo que `T("algo")` pide tiene que estar. Este es el caso que se escapo.
  static const std::regex llamada(R"(\bT\(\"([a-z0-9_]+)\"\))");
  const auto & tabla = barc_gui::tabla();
  int miradas = 0;

  for (const auto & ruta : fuentes()) {
    const std::string texto = sinComentarios(leer(ruta));
    for (auto it = std::sregex_iterator(texto.begin(), texto.end(), llamada);
      it != std::sregex_iterator(); ++it)
    {
      const std::string clave = (*it)[1].str();
      ++miradas;
      EXPECT_NE(tabla.find(clave), tabla.end())
        << "la clave \"" << clave << "\", pedida en "
        << ruta.filename().string()
        << ", no esta en la tabla: saldria en pantalla como <" << clave << "?>";
    }
  }
  // Si el barrido deja de encontrar llamadas, la prueba pasaria sin mirar nada.
  EXPECT_GT(miradas, 50) << "el barrido no esta encontrando las llamadas a T()";
}

TEST(Claves, no_sobra_ninguna_sin_declararla)
{
  // Y al reves: una clave que ya no usa nadie es un resto. Se admite guardarla,
  // pero hay que DECIRLO -- ver guardadas() -- para que la tabla no se llene
  // de textos que ya no se leen.
  //
  // Se buscan cadenas sueltas y no solo llamadas a `T()`: hay claves que se
  // eligen en un switch y viajan en una variable, como las causas de alarma o
  // los nombres de las pestanas.
  static const std::regex cadena(R"(\"([a-z0-9_]+)\")");
  std::set<std::string> citadas;
  for (const auto & ruta : fuentes()) {
    const std::string texto = sinComentarios(leer(ruta));
    for (auto it = std::sregex_iterator(texto.begin(), texto.end(), cadena);
      it != std::sregex_iterator(); ++it)
    {
      citadas.insert((*it)[1].str());
    }
  }

  for (const auto & par : barc_gui::tabla()) {
    const std::string clave(par.first);
    if (citadas.count(clave) || guardadas().count(clave)) {
      continue;
    }
    ADD_FAILURE()
      << "la clave \"" << clave << "\" no la cita nadie. Si sobra, quitala; "
      << "si se guarda a proposito, anadela a guardadas() con el motivo";
  }
}

TEST(Claves, lo_guardado_sigue_estando)
{
  // Una lista de guardadas que nombra claves que ya no existen es una lista
  // que nadie ha releido. Se cae sola cuando pasa.
  const auto & tabla = barc_gui::tabla();
  for (const auto & clave : guardadas()) {
    EXPECT_NE(tabla.find(clave), tabla.end())
      << "guardadas() nombra \"" << clave << "\", que ya no esta en la tabla";
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
