#pragma once
#include <cmath>
#include <cstdint>
#include <deque>
#include <algorithm>
#include <limits>

namespace thrust_altitude {
// Observes PX4's collective command, not RPM or inferred motor-average thrust.
// Call clear() whenever the vehicle is not in a stable, fresh Hold state.
class HoverCapture {
public:
    double duration=2,timeout=.3,spread=.02,minimum=.05,maximum=.85;
    void clear(){samples_.clear();source_=0;}
    void observe(double time,uint64_t source,double value) {
        if(!std::isfinite(time)||!std::isfinite(value)||source==0||value<minimum||value>maximum){clear();return;}
        if(!samples_.empty()&&(time<samples_.back().time||time-samples_.back().time>timeout||source<source_))clear();
        if(source==source_)return;
        source_=source;samples_.push_back({time,value});
        while(samples_.size()>1&&time-samples_[1].time>=duration)samples_.pop_front();
    }
    bool valid(double now) const {
        if(samples_.size()<2||!std::isfinite(now)||now<samples_.back().time||now-samples_.back().time>timeout||
           samples_.back().time-samples_.front().time<duration)return false;
        double lo=maximum,hi=minimum;
        for(const auto &s:samples_){lo=std::min(lo,s.value);hi=std::max(hi,s.value);}
        return hi-lo<=spread;
    }
    double latest() const {return samples_.empty()?std::numeric_limits<double>::quiet_NaN():samples_.back().value;}
    double mean() const {
        if(samples_.empty())return std::numeric_limits<double>::quiet_NaN();
        double sum=0;for(const auto &s:samples_)sum+=s.value;
        return sum/samples_.size();
    }
private:
    struct Sample{double time,value;};
    std::deque<Sample> samples_;
    uint64_t source_=0;
};
}
