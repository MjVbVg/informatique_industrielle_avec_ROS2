// Modèles géométriques direct et inverse du système 5 barres.
// Voir include/five_bars_kinematics/kinematics.hpp pour les conventions.
//
// Les deux modèles reposent sur la même brique : l'intersection de deux cercles.
//   * direct  : A2 et A4 sont connus (bras moteurs) ; A3 est à l2 de A2 et à l3 de A4.
//   * inverse : P est connu ; A2 est à l1 de A1 et à |A2P| de P (le stylo est rigidement
//               lié à link2), puis A4 est à l4 de A5 et à l3 de A3.
// Parmi les deux intersections, on garde celle du mode d'assemblage du robot.

#include "five_bars_kinematics/kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

namespace five_bars_kinematics
{

namespace
{

struct Vec2
{
  double x;
  double y;
};

Vec2 operator+(const Vec2 & a, const Vec2 & b) {return {a.x + b.x, a.y + b.y};}
Vec2 operator-(const Vec2 & a, const Vec2 & b) {return {a.x - b.x, a.y - b.y};}
Vec2 operator*(double k, const Vec2 & a) {return {k * a.x, k * a.y};}
double norm(const Vec2 & a) {return std::hypot(a.x, a.y);}
/// Le vecteur a tourné de +90°.
Vec2 perp(const Vec2 & a) {return {-a.y, a.x};}

/// Intersections du cercle (c0, r0) et du cercle (c1, r1).
/// @return {gauche, droite} : `first` est à GAUCHE du vecteur c0 -> c1, `second` à DROITE ;
///         std::nullopt si les cercles ne se coupent pas.
std::optional<std::pair<Vec2, Vec2>> circleIntersection(
  const Vec2 & c0, double r0, const Vec2 & c1, double r1)
{
  const Vec2 d = c1 - c0;
  const double dist = norm(d);
  if (dist <= 0.0 || dist > r0 + r1 || dist < std::fabs(r0 - r1)) {
    return std::nullopt;
  }
  const Vec2 u = (1.0 / dist) * d;                                     // direction c0 -> c1
  const double a = (r0 * r0 - r1 * r1 + dist * dist) / (2.0 * dist);  // position le long de u
  const double h = std::sqrt(std::max(r0 * r0 - a * a, 0.0));          // écart perpendiculaire
  const Vec2 m = c0 + a * u;
  return std::make_pair(m + h * perp(u), m - h * perp(u));
}

/// Résout a*cos(q) + b*sin(q) = c par la tangente de l'arc moitié.
/// signe = +1 : racine "plus", -1 : racine "moins". std::nullopt si pas de solution.
std::optional<double> demiAngle(double a, double b, double c, double signe)
{
  const double delta = a * a + b * b - c * c;
  if (delta < 0.0) {
    return std::nullopt;
  }
  const double q = 2.0 * std::atan2(b + signe * std::sqrt(delta), c + a);
  return std::atan2(std::sin(q), std::cos(q));  // ramené dans ]-pi, pi]
}
}  // namespace

std::optional<PenPosition> forwardKinematics(const JointAngles & q, const Geometry & g)
{
  const Vec2 a2{g.l1 * std::cos(q.q1), g.l1 * std::sin(q.q1)};
  const Vec2 a4{g.l0 + g.l4 * std::cos(q.q4), g.l4 * std::sin(q.q4)};

  // A3 : à l2 de A2 et à l3 de A4, à GAUCHE du vecteur A2 -> A4.
  const auto a3s = circleIntersection(a2, g.l2, a4, g.l3);
  if (!a3s) {
    return std::nullopt;  // |A2A4| hors de [|l2 - l3|, l2 + l3] : la chaîne ne se ferme pas
  }
  const Vec2 a3 = a3s->first;

  // Stylo : P = A3 + pen_dx * u2 + pen_dy * v2
  const Vec2 u2 = (1.0 / g.l2) * (a3 - a2);
  const Vec2 p = a3 + g.pen_dx * u2 + g.pen_dy * perp(u2);
  return PenPosition{p.x, p.y};
}

std::optional<JointAngles> inverseKinematics(const PenPosition & pen, const Geometry & g)
{
  const double x = pen.x;
  const double y = pen.y;

  // 1. Triangle rigide (A2, A3, P)
  const double L = std::hypot(g.l2 + g.pen_dx, g.pen_dy);     // |A2P|
  const double beta = std::atan2(g.pen_dy, g.l2 + g.pen_dx);  // angle de A2->A3 vers A2->P

  // 2. Chaîne gauche A1 -> A2 -> P : q1+
  const auto q1 = demiAngle(
    2.0 * g.l1 * x, 2.0 * g.l1 * y, x * x + y * y + g.l1 * g.l1 - L * L, +1.0);
  if (!q1) {
    return std::nullopt;
  }

  // 3. A2 puis A3
  const double x2 = g.l1 * std::cos(*q1);
  const double y2 = g.l1 * std::sin(*q1);
  const double q2 = std::atan2(y - y2, x - x2) - beta;
  const double x3 = x2 + g.l2 * std::cos(q2);
  const double y3 = y2 + g.l2 * std::sin(q2);

  // 4. Chaîne droite A5 -> A4 -> A3 : q4-
  const auto q4 = demiAngle(
    2.0 * g.l4 * (x3 - g.l0), 2.0 * g.l4 * y3,
    (x3 - g.l0) * (x3 - g.l0) + y3 * y3 + g.l4 * g.l4 - g.l3 * g.l3, -1.0);
  if (!q4) {
    return std::nullopt;
  }

  return JointAngles{*q1, *q4};
}

}  // namespace five_bars_kinematics
