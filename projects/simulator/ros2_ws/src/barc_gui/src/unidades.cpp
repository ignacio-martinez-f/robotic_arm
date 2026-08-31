#include "barc_gui/unidades.hpp"

#include <cmath>

namespace barc_gui
{

namespace
{
constexpr double kGradoEnRad = 0.017453292519943295;
}

Unidades & Unidades::yo()
{
  static Unidades u;
  return u;
}

bool Unidades::cambiar(Angulo a)
{
  if (a == angulo_) {
    return false;
  }
  angulo_ = a;
  return true;
}

double Unidades::mostrar(double grados) const
{
  return angulo_ == Angulo::Radianes ? grados * kGradoEnRad : grados;
}

double Unidades::aGrados(double valor) const
{
  return angulo_ == Angulo::Radianes ? valor / kGradoEnRad : valor;
}

// "grad" y no "°". El simbolo de grado se lee bien solo, pero al lado de "rad"
// no contrasta: dos etiquetas que hay que comparar de un vistazo se comparan
// mejor si son de la misma clase de cosa. Y de paso desaparece el unico sitio
// donde un caracter no ASCII viajaba por la interfaz.
QString Unidades::sufijo() const
{
  return angulo_ == Angulo::Radianes
         ? QStringLiteral(" rad") : QStringLiteral(" grad");
}

QString Unidades::nombre() const
{
  return angulo_ == Angulo::Radianes
         ? QStringLiteral("rad") : QStringLiteral("grad");
}

int Unidades::decimales() const
{
  // Tres en radianes. Con uno o dos, un paso de un grado -- 0.017 -- saldria
  // como 0.0 y el operador creeria que no se guardo; con cuatro, los numeros se
  // hacen tan largos que no caben seis juntas en una linea. Con tres, el paso
  // mas fino que se ofrece (0.25 grados = 0.004 rad) sigue viendose.
  return angulo_ == Angulo::Radianes ? 3 : 2;
}

QString Unidades::formatear(double grados) const
{
  const double v = mostrar(grados);
  // En grados se quitan los ceros de la derecha -- "90", no "90.00" -- porque
  // los valores son redondos y el cero sobrante solo ocupa. En radianes no lo
  // son, asi que se fija el numero de decimales y las columnas cuadran.
  return angulo_ == Angulo::Radianes
         ? QString::number(v, 'f', decimales())
         : QString::number(v, 'g', 4);
}

}  // namespace barc_gui
