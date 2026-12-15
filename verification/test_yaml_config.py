from pathlib import Path
import sys,tempfile,json,hashlib,runpy,copy
from unittest.mock import patch
from types import SimpleNamespace
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'sitl'))
import controller_config as config
source,doc=config.load()
params=doc['velocity_offboard']['ros__parameters']
assert set(params)==set.union(*config.schema())
checks=[]
def record(name):checks.append(name);print('PASS:',name)
record(f'all {len(params)} declared parameters explicitly present')
with tempfile.TemporaryDirectory(prefix='velocity_yaml_') as tmp:
    tmp=Path(tmp);profile=tmp/'custom.yaml'
    changed=copy.deepcopy(doc);v=changed['velocity_offboard']['ros__parameters']
    v.update(forward_distance_limit_m=1200,planned_brake_distance_m=900,target_collective=.75,transition_duration_s=9,
             recovery_deceleration_mps2=5,distance_braking_deceleration_mps2=4.5,speed_prediction_period_s=.25)
    profile.write_text(yaml.safe_dump(changed,sort_keys=False))
    _,normalized=config.load(profile)
    assert normalized['velocity_offboard']['ros__parameters']['forward_distance_limit_m']==1200.
    assert type(normalized['velocity_offboard']['ros__parameters']['forward_distance_limit_m']) is float
    record('custom YAML values accepted and integers normalized to ROS double')
    for name,value in [('forward_distance_limit_m',50),('distance_braking_deceleration_mps2',25),('planned_brake_distance_m',2000),('recovery_lead_max',.5),
                       ('target_collective',.9),('braking_floor_collective',.9),('braking_tracking_soft_deg',20),('actuator_feedback_timeout_s',.5),('coordination_preview_s',.3),('coordination_horizon_s',1.1),
                       ('coordination_height_guard_m',5),('coordination_vertical_guard_mps',1),('vertical_dob_tau_s',0),('speed_prediction_horizon_s',float('nan')),
                       ('capture_height_on_start','true'),('maximum_height_error_m',4),
                       ('thrust_effectiveness_scale',.49),('thrust_effectiveness_scale',1.51),
                       ('hover_capture_duration_s',.5),('hover_capture_timeout_s',.5),('hover_capture_max_spread',.2)]:
        bad=copy.deepcopy(params);bad[name]=value
        try:config.validate(bad)
        except ValueError:pass
        else:raise AssertionError(name)
    for mode in ['missing','unknown']:
        bad=copy.deepcopy(params)
        if mode=='missing':bad.pop('height_p')
        else:bad['height_pp']=.7
        try:config.validate(bad)
        except ValueError:pass
        else:raise AssertionError(mode)
    duplicate=tmp/'duplicate.yaml'
    duplicate.write_text(source.read_text()+'    height_p: 0.9\n')
    try:config.load(duplicate)
    except ValueError:pass
    else:raise AssertionError('duplicate')
    record('missing/unknown/duplicate keys, invalid types, nonfinite and inconsistent limits rejected')
    module=runpy.run_path(str(ROOT/'verification/aero_support25/prepare.py'))
    main=module['main'];g=main.__globals__;base=g['base']
    fake=tmp/'project';run=fake/'sitl/runs/fixture';run.mkdir(parents=True)
    model=Path('/home/ghm8260/tracking/project/simulation/t022/model.sdf')
    def prepare_stub():
        (run/'simulation/t022').mkdir(parents=True,exist_ok=True)
        (run/'simulation/t022/model.sdf').write_bytes(model.read_bytes())
        air=run/'etc/init.d-posix/airframes/4071_gz_velocity_t022'
        air.parent.mkdir(parents=True,exist_ok=True);air.write_text('# fixture\n')
        (run/'etc/init.d-posix/px4-rc.mavlink').write_text('# fixture\n')
        (run/'manifest.json').write_text(json.dumps({'source_model':str(model),'files':{},'parameters':{}}))
        (fake/'sitl/latest_run.txt').write_text(str(run))
    def verify_stub():
        report=json.loads((run/'manifest.json').read_text())
        for key,value in report['files'].items():
            assert hashlib.sha256((run/key).read_bytes()).hexdigest()==value,key
    g['ROOT']=fake;base.prepare=prepare_stub;base.verify=verify_stub
    with patch.object(g['subprocess'],'run',return_value=SimpleNamespace(stdout='')):
        main(config_path=profile)
        snapshot=yaml.safe_load((run/'controller.yaml').read_text())
        metadata=json.loads((run/'manifest.json').read_text())
        assert snapshot==normalized
        assert metadata['experiment']['forward_distance_limit_m']==1200
        assert metadata['experiment']['target_collective']==.75
        assert metadata['experiment']['transition_s']==9
        assert metadata['experiment']['coordinated_transition_enabled'] is True
        assert metadata['experiment']['vertical_dob_enabled'] is True
        assert metadata['experiment']['recovery_deceleration_mps2']==5
        assert metadata['controller_config']['distance_cli_override_m'] is None
        record('prepare freezes YAML values and matching metadata/hashes (isolated fixture; no simulator)')
        main(distance_m=1300,config_path=profile)
        metadata=json.loads((run/'manifest.json').read_text())
        assert metadata['experiment']['forward_distance_limit_m']==1300
        assert metadata['controller_config']['distance_cli_override_m']==1300
        assert yaml.safe_load(profile.read_text())==changed
        record('legacy distance override is explicit and does not edit source YAML')
(ROOT/'verification/yaml_config_results.json').write_text(json.dumps({'passed':True,'checks':checks},indent=2))
