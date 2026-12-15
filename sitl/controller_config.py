"""Single user-owned controller profile; no flight or process mutations."""
from pathlib import Path
import math,re,yaml
ROOT=Path(__file__).resolve().parents[1]
DEFAULT_CONFIG=ROOT/'config/controller.yaml'
NODE=ROOT/'verification/aero_support25/ros2/velocity_offboard/src/node.cpp'

class UniqueLoader(yaml.SafeLoader): pass
def unique_mapping(loader,node,deep=False):
    result={}
    for key_node,value_node in node.value:
        key=loader.construct_object(key_node,deep=deep)
        if key in result: raise ValueError(f'Duplicate YAML key: {key}')
        result[key]=loader.construct_object(value_node,deep=deep)
    return result
UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG,unique_mapping)

def schema():
    text=NODE.read_text()
    boolean=set(re.findall(r'parameter<bool>\("([^"]+)"',text))
    numeric=set(re.findall(r'number\("([^"]+)"',text))
    numeric.update(set(re.findall(r'PARAM\((\w+)\)',text))-{'name'})
    return numeric,boolean

def validate(params):
    numeric,boolean=schema()
    missing=(numeric|boolean)-params.keys(); unknown=params.keys()-(numeric|boolean)
    if missing or unknown: raise ValueError(f'YAML keys: missing={sorted(missing)}, unknown={sorted(unknown)}')
    for name in boolean:
        if type(params[name]) is not bool: raise ValueError(f'{name} must be true or false')
    for name in numeric:
        v=params[name]
        if type(v) not in (int,float) or not math.isfinite(v): raise ValueError(f'{name} must be a finite number')
        params[name]=float(v)
    signed={'target_height_m','target_yaw_deg','wind_north_mps','wind_east_mps','wind_down_mps'}
    zero={'vertical_speed_i','thrust_min','source_future_tolerance_s','planned_brake_distance_m'}
    for name in numeric-signed:
        if params[name]<0 or (name not in zero and params[name]==0): raise ValueError(f'{name} must be positive')
    def require(ok,message):
        if not ok:raise ValueError(message)
    v=params
    require(.5<=v['thrust_effectiveness_scale']<=1.5,'thrust effectiveness scale must be in [0.5, 1.5]')
    require(v['control_period_s']<=v['hover_capture_timeout_s']<=v['feedback_timeout_s'],'invalid hover feedback timeout')
    require(v['hover_capture_duration_s']>=1 and v['hover_capture_duration_s']>=v['hover_capture_timeout_s'],'hover capture must span at least 1 second')
    require(v['hover_capture_max_spread']<=.1,'hover capture spread must not exceed 0.1')
    require(v['rc_switch_channel'].is_integer() and 1<=v['rc_switch_channel']<=18,'RC channel must be an integer 1..18')
    require(800<=v['rc_switch_off_pwm']<v['rc_switch_on_pwm']<=2200,'invalid RC PWM thresholds')
    require(v['thrust_min']<v['thrust_max']<=.85,'thrust range must fit selected 85% scheduler cap')
    for name in ['target_collective','initial_collective','hover_thrust']:
        require(v['thrust_min']<=v[name]<=v['thrust_max'],name+' outside thrust range')
    require(v['aero_perpendicular_force_scale']==.25,'Keep the selected 25% aerodynamic overlay')
    require(v['speed_height_margin_m']<v['recovery_height_trigger_m']<v['maximum_height_error_m'],'height margin < recovery < stop required')
    require(v['speed_vertical_limit_mps']<v['recovery_vertical_trigger_mps']<v['maximum_vertical_speed_mps'],'speed-priority vertical limit < recovery < stop required')
    require(v['speed_vertical_limit_mps']<=v['vertical_speed_limit_mps'],'speed vertical limit exceeds altitude controller limit')
    require(v['speed_prediction_vertical_limit_mps']<=v['recovery_vertical_trigger_mps'],'prediction vertical limit must not exceed recovery trigger')
    require(v['planned_brake_distance_m']==0 or v['planned_brake_distance_m']<v['forward_distance_limit_m'],'planned brake distance must be below forward boundary (0 disables planned point)')
    require(v['recovery_lead_max']>=1,'recovery lead gain must be at least 1')
    require(v['distance_margin_m']<v['forward_distance_limit_m'],'forward distance must exceed stopping margin')
    require(v['distance_braking_deceleration_mps2']<=v['recovery_deceleration_mps2']<=v['recovery_acceleration_limit_mps2'],'braking budget <= recovery deceleration <= acceleration limit required')
    require(v['distance_nominal_tracking_lag_s']<=v['distance_tracking_lag_cap_s'],'nominal tracking lag must not exceed estimate cap')
    require(v['recovery_speed_mps']<=v['initial_speed_mps'],'Hold handover speed exceeds entry speed')
    require(v['recovery_height_error_m']<v['recovery_height_trigger_m'],'Hold handover height error exceeds recovery trigger')
    require(v['recovery_vertical_speed_mps']<v['recovery_vertical_trigger_mps'],'Hold handover vertical speed exceeds recovery trigger')
    require(v['tilt_max_deg']<=v['measured_tilt_max_deg']<90,'command tilt <= measured tilt < 90 required')
    require(v['recovery_tilt_deg']<v['tilt_max_deg'] and v['initial_tilt_deg']<=v['tilt_max_deg'],'entry/handover tilt outside command limit')
    require(v['transition_duration_s']<v['transition_timeout_s'],'transition duration must be below timeout')
    require(v['control_period_s']<=v['max_step_s'] and v['control_period_s']<.5,'invalid control period')
    require(v['offboard_priming_s']>=1,'Offboard heartbeat priming must be at least 1 second')
    require(v['speed_prediction_step_s']<=v['speed_prediction_horizon_s']<=5,'prediction step <= horizon <= 5 required')
    require(v['speed_prediction_period_s']<=1 and v['speed_gain_release_ratio']<=1,'invalid prediction period/release ratio')
    require(v['coordination_preview_s']<=v['coordination_horizon_s']<=1,'coordination preview <= horizon <= 1 required')
    require(v['coordination_height_guard_m']<v['recovery_height_trigger_m'],'coordination height guard must be below recovery trigger')
    require(v['coordination_vertical_guard_mps']<v['recovery_vertical_trigger_mps'],'coordination vertical guard must be below recovery trigger')
    require(v['thrust_min']<v['braking_floor_collective']<v['thrust_max'],'invalid braking floor')
    require(v['braking_floor_release_speed_mps']<v['braking_floor_full_speed_mps'],'invalid floor speed interval')
    require(v['braking_tracking_soft_deg']<v['braking_tracking_hard_deg'],'invalid braking attitude thresholds')
    require(v['braking_rate_soft_deg_s']<v['braking_rate_hard_deg_s'],'invalid braking rate thresholds')
    require(v['braking_motor_margin']<.2,'invalid motor reserve')
    require(v['braking_thrust_horizon_s']<=.5 and v['braking_velocity_preview_s']<=.5,'braking preview must not exceed 0.5 s')
    require(v['actuator_feedback_timeout_s']<=v['feedback_timeout_s'],'actuator feedback may not be older than state')
    return params

def load(path=None,distance_m=None):
    source=Path(path) if path else DEFAULT_CONFIG
    document=yaml.load(source.read_text(),Loader=UniqueLoader)
    if set(document)!={'velocity_offboard'} or set(document['velocity_offboard'])!={'ros__parameters'}:
        raise ValueError('Expected velocity_offboard: ros__parameters: YAML structure')
    params=document['velocity_offboard']['ros__parameters']
    if distance_m is not None:params['forward_distance_limit_m']=distance_m
    validate(params)
    return source.resolve(),document

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,default=DEFAULT_CONFIG)
    args=parser.parse_args()
    source,document=load(args.config)
    v=document['velocity_offboard']['ros__parameters']
    print(f"Config valid: {source} ({len(v)} parameters)")
    print(f"distance={v['forward_distance_limit_m']:g} m, collective={v['target_collective']:g}, recovery/stop={v['recovery_height_trigger_m']:g}/{v['maximum_height_error_m']:g} m")
