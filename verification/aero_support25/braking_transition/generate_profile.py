"""Generate the offline profile from the production node bindings and central YAML."""
from pathlib import Path
import sys,json
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'sitl'))
from controller_config import load
_,doc=load()
values=doc['velocity_offboard']['ros__parameters']
node=(ROOT/'verification/aero_support25/ros2/velocity_offboard/src/node.cpp').read_text()
body=node[node.index('        ta::Config c;'):node.index('        actuator_feedback_required_=fc.braking_coordination;')]
items=',\n'.join('{'+json.dumps(k)+','+(str(v).lower() if type(v) is bool else str(v))+'}' for k,v in values.items())
text='#pragma once\n#include <map>\n#include <string>\n#include <stdexcept>\nnamespace ta=thrust_altitude;\n'
text+='static const std::map<std::string,double> profile_values={'+items+'};\n'
text+='inline double number(const std::string &key,double){return profile_values.at(key); }\n'
text+='template<class T> T parameter(const std::string &key,T){return static_cast<T>(profile_values.at(key));}\n'
text+='inline ta::FlightConfig verifiedConfig(){\n double thrust_effectiveness_=1;\n'+body+'\nreturn fc; }\n'
(Path(__file__).parent/'generated_profile.hpp').write_text(text)
