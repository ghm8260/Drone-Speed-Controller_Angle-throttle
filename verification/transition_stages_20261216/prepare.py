"""Build three isolated variants from the frozen feedback controller."""
from pathlib import Path
import os,hashlib,shutil,json,difflib,subprocess
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
FB=HERE.parent/'force_feedback_20261216'
GEN=ROOT/'sitl/generated'
BASE=GEN/'feedback_20261216'
STAGE=int(os.environ['TRIAL_STAGE'])
assert STAGE in (1,2,3)
BUILD=GEN/('transition16_s'+str(STAGE))
ROS=BUILD/'src/ros2/velocity_offboard'
CTRL=BUILD/'src/controller'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def create():
    subprocess.run(['sha256sum','--check','--quiet',str(BASE/'hash.txt')],check=True)
    lock=json.loads((FB/'results/serial_plan.json').read_text())
    assert sha(BASE/'controller')==lock['new']['controller']
    shutil.copytree(BASE/'src',BUILD/'src',dirs_exist_ok=True)
    p=CTRL/'aero_thrust_altitude_controller.hpp'
    orig=p.read_text()
    assert sha(p)==lock['new'][p.name]
    s=orig.replace('#pragma once','#pragma once\n#define TRANSITION_TRIAL '+str(STAGE)+'\n#include <chrono>')
    s=s.replace('        const auto desired=(!recovering_', '''        const auto plan_start=std::chrono::steady_clock::now();
        TrialInfo info;
        auto desired=(!recovering_''')
    i=s.index('        const double angle=distance(q_,desired);')
    s=s[:i]+'''        const bool coordinating=c_.coordinated_transition&&!recovering_&&!holding_;
#if TRANSITION_TRIAL >= 2
        if(coordinating)desired=limitPitch(s,desired,target,r.yaw_rad,acc,info);
#endif
'''+s[i:]
    i=s.index('        if(c_.coordinated_transition',i);j=s.index('        q_=candidate;',i)
    s=s[:i]+'''        if(coordinating) {
            const auto raw=candidate;
            candidate=chooseStep(s,raw,acc,r,dt,info);
            out.coordination_scale=std::max(0.,info.scale);
            out.coordination_limited=info.scale<1 || info.constrained;
            out.predicted_transition_height_error=info.predicted.signedHeight();
            const auto elapsed=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-plan_start).count();
            static std::FILE *audit=std::fopen("transition.csv","w");
            if(!audit)throw std::runtime_error("missing transition log");
            static bool init=false;
            if(!init) {
                std::fputs("t,dt,fraction,scale,back,cap,reachable,cap_rad,raw_rad,chosen_rad,peak_h,peak_v,paths,us,du_angle,tilt_rate_limit\\n",audit);
                init=true;
            }
            std::fprintf(audit,"%.8f,%.8f,%.8f,%.8f,%d,%d,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%u,%.4f,%.8f,%.8f\\n",
                s.time_s-start_,dt,fraction,info.scale,info.recoverPitch,info.constrained,info.reachable,info.limit,
                pitchAngle(raw),pitchAngle(candidate),info.predicted.signedHeight(),info.predicted.speed(),info.paths,elapsed,
                distance(q_,candidate),b.attitude_rate_rad_s*dt);
            std::fflush(audit);
        }
'''+s[j:]
    i=s.index('    std::array<double,2> transitionPrediction(');j=s.index('    double plannedStopTime()',i)
    s=s[:i]+'    #include "transition.inc"\n'+s[j:]
    assert 'transitionPrediction(' not in s and s.count('chooseStep(')==1
    p.write_text(s)
    shutil.copy2(HERE/'transition.inc',CTRL/'transition.inc')
    (HERE/f'stage{STAGE}.diff').write_text(''.join(difflib.unified_diff(orig.splitlines(True),s.splitlines(True),fromfile='feedback/'+p.name,tofile=f'S{STAGE}/'+p.name)))
if __name__=='__main__':create()

