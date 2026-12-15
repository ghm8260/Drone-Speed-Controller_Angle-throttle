#pragma once
#include "thrust_altitude_controller.hpp"
#include <stdexcept>
#include "propulsion_lut.hpp"

// SITL nominal forces. The AMAX LUT predicts axial thrust, while rotor drag
// retains the original effective angular speed model.
namespace thrust_altitude {
using Matrix3 = std::array<Vector3,3>;
inline Matrix3 rotation(const Quaternion &q) {
    const double w=q[0],x=q[1],y=q[2],z=q[3];
    return {{{1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)},
             {2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)},
             {2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)}}};
}
inline Vector3 rotate(const Matrix3 &m,const Vector3 &v,bool transpose=false) {
    Vector3 out{};
    for(int i=0;i<3;++i) for(int j=0;j<3;++j) out[i]+=(transpose?m[j][i]:m[i][j])*v[j];
    return out;
}
inline double length(const Vector3 &v) { return std::sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]); }
struct AeroConfig {
    double mass=5, gravity=9.798261091, scheduler_gravity=9.81, hover=.188;
    double density=1.21, cda_xy=.19, cda_z=.0215, rotor_drag=8.06428e-5;
    double motor_constant=.00001781, prop_diameter=.23, max_omega=1915.85;
    // Physical thrust correction AFTER the nominal command/RPM/CT(J) mapping.
    // Keep hover and motor_constant nominal: changing both would double-correct.
    double thrust_effectiveness=1;
    Vector3 wind_ned{};
    double perpendicular_force_scale=.25; // diagnostic surrogate: retain aerodynamic work along air velocity
};
struct Forces {
    Vector3 aero_ned{}, total_ned{}; // exclude gravity; NED down positive
    double ct_ratio=1, advance_ratio=0, thrust=0;
};
inline Forces forces(const AeroConfig &c,const Quaternion &q,double u,const Vector3 &velocity) {
    const auto R=rotation(q);
    Vector3 air{}; for(int i=0;i<3;++i) air[i]=velocity[i]-c.wind_ned[i];
    const auto vb=rotate(R,air,true);
    const double omega=std::min(c.max_omega,std::sqrt(std::max(0.,u)*c.mass*c.scheduler_gravity/(4*c.hover*c.motor_constant)));
    const double axial=std::max(0.,-vb[2]);
    constexpr std::array<double,22> js{0,.1,.2,.3,.4,.5,.6,.7,.8,.9,1,1.1,1.2,1.3,1.4,1.5,1.6,1.75,1.9,2.2,3,5};
    constexpr std::array<double,22> cs{1,.974,.946,.917,.886,.853,.819,.781,.740,.695,.645,.587,.517,.427,.283,.202,.150,.110,.090,.080,.080,.080};
    Forces f;
    if(axial>.5 && omega/(2*pi)>=1) {
        f.advance_ratio=axial/(omega/(2*pi)*c.prop_diameter);
        f.ct_ratio=0; // the scheduler's actual table-end behavior
        for(size_t i=0;i+1<js.size();++i) if(f.advance_ratio<js[i+1]) {
            f.ct_ratio=cs[i]+(cs[i+1]-cs[i])*(f.advance_ratio-js[i])/(js[i+1]-js[i]); break;
        }
    }
    const double effective_omega=omega*std::sqrt(f.ct_ratio);
    const double xy=std::hypot(vb[0],vb[1]), k=.5*c.density;
    Vector3 fb{-k*c.cda_xy*xy*vb[0]-4*c.rotor_drag*effective_omega*vb[0],
               -k*c.cda_xy*xy*vb[1]-4*c.rotor_drag*effective_omega*vb[1],
               -k*c.cda_z*std::abs(vb[2])*vb[2]};
    f.aero_ned=rotate(R,fb);
    const double vv=air[0]*air[0]+air[1]*air[1]+air[2]*air[2];
    if(vv>1e-12 && c.perpendicular_force_scale!=1) {
        const double projection=(f.aero_ned[0]*air[0]+f.aero_ned[1]*air[1]+f.aero_ned[2]*air[2])/vv;
        for(int i=0;i<3;++i) {
            const double parallel=projection*air[i];
            f.aero_ned[i]=parallel+c.perpendicular_force_scale*(f.aero_ned[i]-parallel);
        }
    }
    const double static_thrust=amax_lut::totalThrust(u,0.);
    const double loaded_thrust=amax_lut::totalThrust(u,axial);
    f.thrust=c.thrust_effectiveness*loaded_thrust;
    // Diagnostic only. The drag above still uses the original effective omega.
    f.ct_ratio=static_thrust>0 ? loaded_thrust/static_thrust : 1.;
    for(int i=0;i<3;++i) f.total_ned[i]=f.aero_ned[i]-R[i][2]*f.thrust;
    return f;
}
} // namespace thrust_altitude
