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
  // En radianes un paso de un grado son 0,017: con un decimal saldria como
  // cero y el operador creeria que no se guardo.
  return angulo_ == Angulo::Radianes ? 4 : 2;
}

}  // namespace barc_gui
