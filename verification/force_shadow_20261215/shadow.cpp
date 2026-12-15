// Isolated SITL diagnostic. Only subscribes to PX4 outputs, never sends a command.
#include "adaptive_force_estimator.hpp"
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <net/if.h>
namespace pm=px4_msgs::msg;
namespace fs=force_shadow;
using I=std::int64_t;
using Clock=std::chrono::steady_clock;
static I now_us(){
    return std::chrono::duration_cast<std::chrono::microseconds>(Clock::now().time_since_epoch()).count();
}
template<class M> static std::string out_topic(std::string name){
    std::string topic="/fmu/out/"+name;
    if constexpr(M::MESSAGE_VERSION>0)topic+="_v"+std::to_string(M::MESSAGE_VERSION);
    return topic;
}

class Diagnostic final:public rclcpp::Node {
    using Att=pm::VehicleAttitude;
    using Pos=pm::VehicleLocalPosition;
    using Cmd=pm::VehicleAttitudeSetpoint;
    using Nav=pm::VehicleStatus;
    rclcpp::Subscription<Att>::SharedPtr att_;
    rclcpp::Subscription<Pos>::SharedPtr pos_;
    rclcpp::Subscription<Cmd>::SharedPtr cmd_;
    rclcpp::Subscription<Nav>::SharedPtr nav_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::ofstream samples_,commands_,events_;
    fs::Motor motor_;
    fs::Estimator est_;
    fs::V vel_{};
    fs::Q q_{};
    const I clock_base_=now_us();
    I origin_=clock_base_,next_=0,ta_=0,tp_=0,tu_=0,last_status_=0;
    bool active_=false;
    unsigned segment_=0;
    static constexpr I period=8000;
    double sec(I t)const{return (t-origin_)*1e-6;}
    // Flush ticks strictly before each new arrival, using previous samples only.
    // The independent 8 ms replay clock matches the Python input grid.
    I advance(){
        I t=now_us();
        if(!active_)return t;
        if(t-next_>100000){
            events_<<t<<",backlog,"<<segment_<<'\n';
            est_.reset(); next_=t;
        }
        while(next_<t){
            const I at=next_;
            next_+=period;
            if(at-tp_>100000||at-ta_>100000||at-tu_>150000||at-last_status_>1200000||!motor_.ready()){
                est_.reset();events_<<at<<",gap,"<<segment_<<'\n';continue;
            }
            const auto tic=Clock::now();
            auto y=est_.sample(sec(at),vel_,q_,motor_.at((at-clock_base_)*1e-6));
            const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-tic).count();
            samples_<<segment_<<','<<at<<','<<origin_<<','<<tp_<<','<<ta_<<','<<tu_;
            for(double a:vel_)samples_<<','<<a;
            for(double a:q_)samples_<<','<<a;
            samples_<<','<<y.motor<<','<<y.axial<<','<<y.lut<<','<<y.gain<<','<<y.force
                    <<','<<y.drag_x<<','<<y.drag_y<<','<<y.drag_z<<','<<y.updated<<','<<ns<<','<<t-at<<'\n';
        }
        return t;
    }
public:
    explicit Diagnostic(const rclcpp::NodeOptions& opt):
        rclcpp::Node("velocity_force_shadow",opt),
        samples_("shadow_samples.csv"),commands_("shadow_commands.csv"),events_("shadow_events.csv"){
        if(!samples_||!commands_||!events_)throw std::runtime_error("unable to create diagnostic log");
        samples_<<std::setprecision(17)<<"segment,at,origin,pos_rx,att_rx,cmd_rx,vx,vy,vz,q0,q1,q2,q3,motor,axial,lut,gain,thrust,dx,dy,dz,updated,compute_ns,lag_us\n";
        commands_<<std::setprecision(17)<<"at,command\n";
        events_<<"at,event,segment\n";
        auto qos=rclcpp::SensorDataQoS().keep_last(8);
        att_=create_subscription<Att>(out_topic<Att>("vehicle_attitude"),qos,[this](Att::UniquePtr m){
            auto t=advance();
            fs::Q q{m->q[0],m->q[1],m->q[2],m->q[3]};
            double n=thrust_altitude::dot(q,q);
            if(n>.81&&n<1.21){q_=q;ta_=t;}
        });
        pos_=create_subscription<Pos>(out_topic<Pos>("vehicle_local_position"),qos,[this](Pos::UniquePtr m){
            auto t=advance();fs::V v{m->vx,m->vy,m->vz};
            if(m->v_xy_valid&&m->v_z_valid&&fs::inner(v,v)<1.e6){vel_=v;tp_=t;}
        });
        cmd_=create_subscription<Cmd>(out_topic<Cmd>("vehicle_attitude_setpoint"),qos,[this](Cmd::UniquePtr m){
            auto t=advance();const double u=-m->thrust_body[2];
            if(u>=0&&u<=1){
                motor_.push((t-clock_base_)*1e-6,u);tu_=t;
                commands_<<t<<','<<u<<'\n';
            }
        });
        nav_=create_subscription<Nav>(out_topic<Nav>("vehicle_status"),qos,[this](Nav::UniquePtr m){
            auto t=advance();last_status_=t;
            bool on=m->nav_state==Nav::NAVIGATION_STATE_OFFBOARD;
            if(on!=active_){
                active_=on;
                if(on){origin_=t;next_=t;est_.reset();++segment_;}
                events_<<t<<','<<(on?"entry":"exit")<<','<<segment_<<std::endl;
                samples_.flush();commands_.flush();
            }
        });
        timer_=create_wall_timer(std::chrono::milliseconds(4),[this](){advance();});
    }
};

int main(int argc,char** argv){
    try{
        if(!std::filesystem::exists("ISOLATED_SOFTWARE_TEST")||
           !std::filesystem::exists("SHADOW_SITL_ONLY"))
            throw std::runtime_error("isolated shadow fixture required");
        auto *ifs=if_nameindex();
        if(!ifs)throw std::runtime_error("network enumeration failed");
        bool isolated=true;
        for(auto* it=ifs;it->if_index;++it) if(std::string(it->if_name)!="lo")isolated=false;
        if_freenameindex(ifs);
        if(!isolated)throw std::runtime_error("loopback namespace required");
        rclcpp::init(argc,argv);
        rclcpp::NodeOptions options;
        options.enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
        rclcpp::spin(std::make_shared<Diagnostic>(options));
        if(rclcpp::ok())rclcpp::shutdown();
    }catch(const std::exception& e){
        std::cerr<<"Shadow stopped: "<<e.what()<<'\n';return 1;
    }
    return 0;
}

