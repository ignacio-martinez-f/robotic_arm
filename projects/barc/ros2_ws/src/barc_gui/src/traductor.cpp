#include "barc_gui/textos.hpp"

#include <QRegularExpression>
#include <QSet>

namespace barc_gui
{

namespace
{
const QString kCodigos[kNumIdiomas] = {QStringLiteral("es"), QStringLiteral("en")};
const QString kNombres[kNumIdiomas] = {QStringLiteral("Espanol"), QStringLiteral("English")};
}  // namespace

QString codigo(Idioma idioma) {return kCodigos[static_cast<std::size_t>(idioma)];}
QString nombre(Idioma idioma) {return kNombres[static_cast<std::size_t>(idioma)];}

bool Traductor::cambiar(Idioma idioma)
{
  if (idioma == idioma_) {
    return false;
  }
  idioma_ = idioma;
  return true;
}

bool Traductor::cambiar(const QString & c)
{
  for (std::size_t i = 0; i < kNumIdiomas; ++i) {
    if (kCodigos[i] == c) {
      return cambiar(static_cast<Idioma>(i));
    }
  }
  // Un idioma que no existe se ignora y se deja el que habia: es preferible a
  // dejar la ventana en un estado que nadie eligio.
  return false;
}

QString Traductor::operator()(const std::string & clave) const
{
  const auto & todos = tabla();
  auto it = todos.find(clave);
  if (it == todos.end()) {
    return QStringLiteral("<%1?>").arg(QString::fromStdString(clave));
  }
  return it->second[static_cast<std::size_t>(idioma_)];
}

Traductor & t()
{
  static Traductor unico;
  return unico;
}

std::vector<std::string> comprobar()
{
  std::vector<std::string> problemas;
  // Los huecos de Qt son %1..%9. Se cuentan por NUMERO y no por cantidad: dos
  // textos pueden tener dos huecos cada uno y ser %1 %2 en uno y %1 %3 en otro,
  // y entonces `arg()` deja uno sin rellenar a la vista de quien lo lea.
  static const QRegularExpression hueco(QStringLiteral("%(\\d)"));

  for (const auto & [clave, entrada] : tabla()) {
    QSet<QString> referencia;
    for (std::size_t i = 0; i < kNumIdiomas; ++i) {
      const QString & texto = entrada[i];
      if (texto.isEmpty()) {
        problemas.push_back(clave + ": " + kCodigos[i].toStdString() + " vacio");
      }
      QSet<QString> encontrados;
      auto it = hueco.globalMatch(texto);
      while (it.hasNext()) {
        encontrados.insert(it.next().captured(1));
      }
      if (i == 0) {
        referencia = encontrados;
      } else if (encontrados != referencia) {
        problemas.push_back(clave + ": huecos distintos entre idiomas");
      }
    }
  }
  return problemas;
}

}  // namespace barc_gui
