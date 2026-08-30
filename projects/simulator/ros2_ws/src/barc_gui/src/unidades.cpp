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

QString Unidades::sufijo() const
{
  return angulo_ == Angulo::Radianes
         ? QStringLiteral(" rad") : QStringLiteral(" °");
}

QString Unidades::nombre() const
{
  return angulo_ == Angulo::Radianes
         ? QStringLiteral("rad") : QStringLiteral("°");
}

int Unidades::decimales() const
{
  // En radianes un paso de un grado son 0,017: con un decimal saldria como
  // cero y el operador creeria que no se guardo.
  return angulo_ == Angulo::Radianes ? 4 : 2;
}

}  // namespace barc_gui
