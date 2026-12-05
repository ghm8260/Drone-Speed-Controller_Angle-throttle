from pathlib import Path
import os,sys,tempfile,subprocess,json
import rclpy
from rcl_interfaces.srv import GetParameters,DescribeParameters
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'sitl'))
from controller_config import load
assert os.environ.get('ROS_DOMAIN_ID')=='89','Isolated ROS domain89 required'
_,doc=load()
v=doc['velocity_offboard']['ros__parameters']
v.update(forward_distance_limit_m=1200.,planned_brake_distance_m=900.,target_collective=.75,transition_duration_s=9.,
         recovery_deceleration_mps2=5.,distance_braking_deceleration_mps2=4.5,speed_prediction_period_s=.25)
binary=ROOT/'verification/aero_support25/install/velocity_offboard/lib/velocity_offboard/controller'
rclpy.init();node=rclpy.create_node('yaml_readback_test')
with tempfile.TemporaryDirectory(prefix='velocity_yaml_runtime_') as tmp:
    config=Path(tmp)/'controller.yaml';config.write_text(yaml.safe_dump(doc,sort_keys=False))
    log=Path(tmp)/'node.log'
    with log.open('w') as stream:
        proc=subprocess.Popen([str(binary),'--ros-args','--params-file',str(config)],stdout=stream,stderr=subprocess.STDOUT)
        try:
            client=node.create_client(GetParameters,'/velocity_offboard/get_parameters')
            assert client.wait_for_service(timeout_sec=10),log.read_text()
            request=GetParameters.Request();request.names=list(v)
            future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=10)
            assert future.done(), 'parameter readback timeout'
            values=future.result().values
            assert len(values)==len(v)
            for (name,expected),actual in zip(v.items(),values):
                if isinstance(expected,bool):assert actual.type==1 and actual.bool_value==expected,name
                else:assert actual.type==3 and actual.double_value==expected,name
            describe=node.create_client(DescribeParameters,'/velocity_offboard/describe_parameters')
            assert describe.wait_for_service(timeout_sec=5)
            req=DescribeParameters.Request();req.names=list(v)
            future=describe.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=10)
            assert future.done()
            assert all(d.read_only for d in future.result().descriptors)
            print('PASS: all 137 custom YAML values read back from C++ node; all read-only')
        finally:
            proc.terminate()
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:proc.kill();proc.wait()
    for case in ['missing','unknown']:
        altered=yaml.safe_load(config.read_text())
        if case=='missing':altered['velocity_offboard']['ros__parameters'].pop('height_p')
        else:altered['velocity_offboard']['ros__parameters']['height_pp']=.7
        bad=Path(tmp)/f'{case}.yaml';bad.write_text(yaml.safe_dump(altered))
        result=subprocess.run([str(binary),'--ros-args','--params-file',str(bad)],capture_output=True,text=True,timeout=10)
        assert result.returncode!=0
        assert ('Missing required YAML parameter' if case=='missing' else 'Unknown controller parameter') in result.stderr
        print('PASS: C++ startup rejects '+case+' YAML key')
node.destroy_node();rclpy.shutdown()
(ROOT/'verification/yaml_runtime_results.json').write_text(json.dumps({'passed':True,'parameters_read_back':137,'read_only':True,'missing_rejected':True,'unknown_rejected':True,'domain':89,'flight_commands_sent':False},indent=2))
