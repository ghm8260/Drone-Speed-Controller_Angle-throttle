"""Generate the isolated controller from the same sources as the baseline. All edits are confined to the build copy."""
import shutil,hashlib,json,difflib
from pathlib import Path
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
BASE=ROOT/'sitl/runs/dragtest_REF_ge9uy9qn'
BUILD=ROOT/'sitl/generated/feedback_20261216'
SUP=HERE.parent/'aero_support25'
CTRL=BUILD/'src/controller'
ROS=BUILD/'src/ros2/velocity_offboard'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def replace(s,a,b,count=1):
    assert s.count(a)==count,(a,s.count(a))
    return s.replace(a,b)
def create():
    (ROS/'src').mkdir(exist_ok=True,parents=True)
    CTRL.mkdir(parents=True,exist_ok=True)
    m=json.loads((BASE/'manifest.json').read_text())
    for path in (SUP/'controller').glob('*.hpp'):
        if path.name in m['files']:assert sha(path)==m['files'][path.name]
        shutil.copy2(path,CTRL/path.name)
    for name in ['CMakeLists.txt','package.xml','src/node.cpp']:
        shutil.copy2(SUP/'ros2/velocity_offboard'/name,ROS/name)
    assert sha(ROS/'src/node.cpp')==m['files']['node.cpp']
    shutil.copy2(HERE/'feedback.hpp',CTRL/'feedback.hpp')
    orig={}
    path=CTRL/'adaptive_force_estimator.hpp'
    src=orig[path]=path.read_text()
    i=src.index('        const double stat=')
    j=src.index('        Row row{};',i)
    pred=src[i:j]
    # Cache only the coefficients before the current observation is consumed.
    a=pred.index('        const double gain=')
    b=pred.index('        const double fit=')
    e=pred.index('        const double correction=')
    cache=pred[a:b]+'''        gain_=gain;
        c0_=(d*gx_-xy_*gy_)/det; c1_=(a*gy_-xy_*gx_)/det;
        const double predicted=predict(u,axial,nominal.thrust);
'''
    body=pred[:a]+'        const double fit=f0*c0_+f1*c1_;\n'+pred[e:].replace('nominal.thrust','base')
    src=src[:i]+pred[:a]+cache+src[j:]
    src=replace(src,'    void reset() {','''private:
    double gain_=1,c0_=0,c1_=0;
public:
    double gain() const {return gain_;}
    double predict(double u,double axial,double base) const {
'''+body+'''        return predicted;
    }
    void reset() {
        gain_=1;c0_=c1_=0;''')
    path.write_text(src)
    path=CTRL/'aero_thrust_altitude_controller.hpp'
    src=orig[path]=path.read_text()
    src=replace(src,'struct FlightState : State','''} // namespace thrust_altitude
#include "feedback.hpp"
namespace thrust_altitude {
struct FlightState : State''')
    src=replace(src,'class AeroController {','class AeroController {\n    Feedback feedback_;')
    src=replace(src,'forces(c_.aero,','feedback_.evaluate(c_.aero,',6)
    src=replace(src,'        const auto initial_forces=', '        feedback_.reset(s.time_s,s.velocity_ned,s.q_body_to_ned,u);\n        const auto initial_forces=')
    src=replace(src,'        const double predicted_vertical=', '''        const auto correction=feedback_.sample(s.time_s,s.velocity_ned,s.q_body_to_ned,modeled_collective_,u_);
        const double nominal_vertical=-forces(c_.aero,s.q_body_to_ned,modeled_collective_,previous_velocity_).total_ned[2]/c_.aero.mass-c_.aero.gravity;
        const double predicted_vertical=''')
    src=replace(src,'        return out;\n    }\nprivate:', '''        feedback_.log(s.time_s,dt,recovering_,correction,predicted_vertical-nominal_vertical,
            vertical_disturbance_,vertical_residual,out.dob_frozen,u_,out.speed_priority_active,fraction,feasible);
        return out;
    }
private:''')
    path.write_text(src)
    path=ROS/'src/node.cpp'
    src=orig[path]=path.read_text()
    src=replace(src,'int main(int argc,char **argv) {','''#include <net/if.h>
#include <filesystem>
int main(int argc,char **argv) {
    if(!std::filesystem::exists("ISOLATED_SOFTWARE_TEST") ||
       !std::filesystem::exists("FORCE_FEEDBACK_SITL_ONLY")) return 77;
    auto *ifs=if_nameindex();
    if(!ifs) return 77;
    bool local=true;
    for(auto* it=ifs;it->if_index;++it) if(std::string(it->if_name)!="lo") local=false;
    if_freenameindex(ifs);
    if(!local) return 77;''')
    path.write_text(src)
    (HERE/'controller.diff').write_text(''.join(''.join(difflib.unified_diff(s.splitlines(True),p.read_text().splitlines(True),fromfile='a/'+str(p.relative_to(BUILD/'src')),tofile='b/'+str(p.relative_to(BUILD/'src')))) for p,s in orig.items()))
if __name__=='__main__':create()

