#pragma once
// Estimate total drag and axial thrust corrections from the nominal model.
#include "aero_forces.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace force_shadow {
using V = thrust_altitude::Vector3;
using Q = thrust_altitude::Quaternion;
inline double inner(const V& a,const V& b) {
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
struct Observation {
    double motor, axial, lut, gain, force, drag_x, drag_y, drag_z;
    bool updated;
};

// Exact, piecewise-constant command response. The estimator samples this
// state independently of the (potentially slower) command message stream.
class Motor {
    double t_=0, input_=0, state_=0;
    bool ready_=false;
public:
    bool ready() const {return ready_;}
    double at(double t) const {
        if(!ready_ || t<t_) throw std::invalid_argument("invalid command clock");
        return input_+(state_-input_)*std::exp(-(t-t_)/.025);
    }
    void push(double t,double u) {
        if(!std::isfinite(t)||!std::isfinite(u)||u<0||u>1)
            throw std::invalid_argument("invalid collective");
        state_=ready_?at(t):u;
        t_=t;input_=u;ready_=true;
    }
};

class Estimator {
    // Column groups for the trailing trapezoidal means:
    // axis, nominal thrust vector, drag, corrected total incl. gravity, C+ features.
    using Row=std::array<double,14>;
    struct Frame {double t; V v; Row row;};
    std::array<Frame,9> ring_{};
    unsigned count_=0;
    double info_=0, cross_=0, xx_=0, xy_=0, yy_=0, gx_=0, gy_=0;
    const thrust_altitude::AeroConfig aero_{};
    double gain_=1,c0_=0,c1_=0;
public:
    double gain() const {return gain_;}
    double predict(double u,double axial,double base) const {
        const double stat=thrust_altitude::amax_lut::totalThrust(u,0);
        const double flow=std::clamp(axial/(80*std::sqrt(std::max(.05,u))),0.,1.3);
        const double f0=stat/100.,f1=stat*flow*(.5+flow)/100.;
        // Use only the previous fit. No current innovation enters this prediction.
        const double fit=f0*c0_+f1*c1_;
        const double correction=std::max(-base,std::clamp(fit,-.65*stat,.65*stat));
        const double z=std::clamp((std::abs(correction)-3.)/3.,0.,1.);
        const double predicted=base+correction*z*z*(3.-2.*z);
        return predicted;
    }
    void reset() {
        gain_=1;c0_=c1_=0;
        count_=0;
        info_=cross_=xx_=xy_=yy_=gx_=gy_=0;
    }
    Observation sample(double t, const V& v, Q q, double u) {
        const auto prev=(count_+8)%9;
        if(!std::isfinite(t)||!std::isfinite(u)||u<0||u>1||
           !std::isfinite(inner(v,v))||inner(v,v)>1.e6||
           (count_ && t<=ring_[prev].t))
            throw std::invalid_argument("invalid position sample");
        const auto length=std::sqrt(thrust_altitude::dot(q,q));
        if(!std::isfinite(length)||length<.9||length>1.1)
            throw std::invalid_argument("invalid attitude");
        for(auto& val:q)val/=length;
        const auto R=thrust_altitude::rotation(q);
        const V axis{-R[0][2],-R[1][2],-R[2][2]};
        const double axial=std::max(0.,inner(axis,v));
        const auto nominal=thrust_altitude::forces(aero_,q,u,v);
        const double stat=thrust_altitude::amax_lut::totalThrust(u,0);
        const double flow=std::clamp(axial/(80*std::sqrt(std::max(.05,u))),0.,1.3);
        const double f0=stat/100.,f1=stat*flow*(.5+flow)/100.;
        // Use only the previous fit. No current innovation enters this prediction.
        const double gain=1+std::clamp(cross_/(info_+9.),-.5,.5);
        const double a=xx_+.035, d=yy_+.035, det=a*d-xy_*xy_;
        gain_=gain;
        c0_=(d*gx_-xy_*gy_)/det; c1_=(a*gy_-xy_*gx_)/det;
        const double predicted=predict(u,axial,nominal.thrust);
        Row row{};
        for(unsigned i=0;i<3;++i){
            row[i]=axis[i];
            row[3+i]=axis[i]*nominal.thrust;
            row[6+i]=nominal.aero_ned[i];
            row[9+i]=row[3+i]+gain*row[6+i];
        }
        row[11]+=aero_.mass*aero_.gravity;
        row[12]=f0;row[13]=f1;
        ring_[count_%9]={t,v,row};
        ++count_;
        const auto n=std::min(9u,count_);
        const auto first=count_-n;
        const auto &past=ring_[first%9];
        const double span=t-past.t;
        const bool update=past.t>=0 && span>=.04 && span<=.1;
        if(update) {
            Row mean{};
            for(unsigned j=first+1;j<count_;++j) {
                const auto &p=ring_[(j-1)%9], &s=ring_[j%9];
                for(unsigned k=0;k<mean.size();++k)
                    mean[k]+=.5*(s.t-p.t)*(p.row[k]+s.row[k]);
            }
            for(double& e:mean)e/=span;
            V dir{},r{},drag{},motion{};
            for(unsigned i=0;i<3;++i) {
                dir[i]=mean[i];drag[i]=mean[6+i];
                const double delta=aero_.mass*(v[i]-past.v[i])/span;
                r[i]=delta-mean[9+i];
                motion[i]=delta-mean[3+i]-drag[i];
            }
            motion[2]-=aero_.mass*aero_.gravity;
            const double ns=inner(dir,dir);
            const double error=std::clamp(inner(r,dir)/std::max(.1,ns),-120.,120.);
            const double reduction=inner(drag,dir)/std::max(ns,1.e-18);
            for(unsigned i=0;i<3;++i)drag[i]-=reduction*dir[i];
            const double w=std::exp(-(t-ring_[prev].t)/.55);
            info_=w*info_+(1-w)*inner(drag,drag);
            cross_=w*cross_+(1-w)*inner(drag,motion);
            const double x=mean[12], y=mean[13];
            xx_=w*xx_+x*x; xy_=w*xy_+x*y; yy_=w*yy_+y*y;
            gx_=w*gx_+x*error;gy_=w*gy_+y*error;
        }
        return {u,axial,nominal.thrust,gain,predicted,
                gain*row[6],gain*row[7],gain*row[8],update};
    }
};
} // namespace force_shadow
