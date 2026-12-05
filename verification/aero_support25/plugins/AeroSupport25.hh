#pragma once
// Diagnostic force overlay only. Preserve aerodynamic work and axial resistance.
// Fixed in this experiment so a launch environment cannot silently restore full support.
namespace t022_support25 {
constexpr double scale=.25;
template<class Vector> Vector apply(const Vector &force,const Vector &airVelocity) {
 const double vv=airVelocity.SquaredLength();
 if(vv<=1e-12) return force;
 const Vector parallel=(force.Dot(airVelocity)/vv)*airVelocity;
 return parallel+scale*(force-parallel);
}
}
