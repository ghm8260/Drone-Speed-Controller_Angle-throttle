#pragma once
#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <vector>
#include <sdf/Element.hh>

namespace amax {
struct Propeller {
  struct Point { double j, ct, cp; };
  std::vector<Point> polar;
  double inputScale{}, volts{}, ke{}, resistance{}, rho{}, diameter{}, advisory{};
  bool above = false;
  static constexpr double tau = 6.283185307179586;

  void configure(const sdf::ElementPtr &s) {
    inputScale = s->Get<double>("inputScale");
    volts = s->Get<double>("busVoltage");
    ke = 60 / (tau * s->Get<double>("kvRpmPerVolt"));
    resistance = s->Get<double>("effectiveLossOhm");
    rho = s->Get<double>("airDensity");
    diameter = s->Get<double>("propDiameter");
    advisory = s->Get<double>("advisoryRpm");
    std::istringstream in(s->Get<std::string>("apcPolar"));
    Point p;
    while (in >> p.j >> p.ct >> p.cp) {
      if ((!polar.empty() && p.j <= polar.back().j) || p.ct < 0 || p.cp < 0)
        throw std::invalid_argument("Invalid APC polar");
      polar.push_back(p);
    }
    if (polar.size() < 2 || polar.front().j != 0 || polar.back().ct != 0 ||
        !(inputScale > 0 && volts > 0 && ke > 0 && std::isfinite(ke) &&
          resistance > 0 && rho > 0 && diameter > 0 && advisory > 0))
      throw std::invalid_argument("Invalid propulsion parameters");
  }

  Point coefficients(double w, double axial) const {
    const double j = std::max(0., axial)*tau / (std::max(w, 1e-9)*diameter);
    for (size_t i = 1; i < polar.size(); ++i) {
      const auto &a = polar[i-1], &b = polar[i];
      if (j <= b.j) {
        const double t = (j-a.j)/(b.j-a.j);
        return {j, a.ct+t*(b.ct-a.ct), a.cp+t*(b.cp-a.cp)};
      }
    }
    // Outside the positive-thrust table, retain endpoint power coefficient.
    return {j, 0., polar.back().cp};
  }

  double torque(double w, double cp) const {
    return rho * cp * (w/tau)*(w/tau) * std::pow(diameter, 5) / tau;
  }

  double equilibrium(double input, double axial) const {
    // Input is proportional to sqrt(normalized actuator command).
    const double applied = volts * std::clamp(input/inputScale, 0., 1.);
    if (applied <= 0.) return 0.;
    double lo = 0., hi = applied / ke;
    for (int i = 0; i < 32; ++i) {
      const double w = (lo+hi)*0.5;
      const double load = torque(w, coefficients(w, axial).cp);
      if (ke*w + resistance*load/ke < applied) lo = w;
      else hi = w;
    }
    return (lo+hi)*0.5;
  }
};
}
