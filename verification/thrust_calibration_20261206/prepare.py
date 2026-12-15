"""Plant-only uncertainty; keep controller, PX4 and scheduler mapping fixed."""
from pathlib import Path
import argparse, hashlib, json, os, runpy, subprocess, yaml, xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parents[2]
HERE=Path(__file__).resolve().parent
CASES={'nominal':(1.,1.,1.),'corrected70':(.7,1.,1.),'corrected130':(1.3,1.,1.)}
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def prepare(mode='off'):
 assert mode=='off'
 case=os.environ['MISMATCH_CASE']; kt,air,tau=CASES[case]
 profile=yaml.safe_load((ROOT/'config/controller.yaml').read_text())
 profile['velocity_offboard']['ros__parameters']['thrust_effectiveness_scale']=kt
 (HERE/'profiles').mkdir(exist_ok=True);config=HERE/'profiles'/f'{case}.yaml';config.write_text(yaml.safe_dump(profile,sort_keys=False))
 subprocess.run(['python3',str(ROOT/'sitl/prepare.py'),'prepare','--scheduler-redistribution','off','--config',str(config)],check=True)
 run=Path((ROOT/'sitl/latest_run.txt').read_text().strip())
 sdf=run/'simulation/t022/model.sdf';before=sdf.read_bytes();tree=ET.parse(sdf);model=tree.getroot().find('model')
 changed=[]
 def scale(plugin,key,factor):
  e=plugin.find(key);assert e is not None
  original=float(e.text);e.text=format(original*factor,'.16g')
  changed.append({'plugin':plugin.attrib['name'],'motor':plugin.findtext('motorNumber'),'field':key,'before':original,'after':float(e.text)})
 motors=[p for p in model.findall('plugin') if p.find('motorNumber') is not None];assert len(motors)==4
 for p in motors:
  scale(p,'motorConstant',kt)
  scale(p,'timeConstantUp',tau);scale(p,'timeConstantDown',tau)
  scale(p,'rotorDragCoefficient',air)
 drag=model.find("plugin[@name='custom_drag::AnisotropicDrag']")
 for key in ['cda_x','cda_y','cda_z']:scale(drag,key,air)
 sched=model.find("plugin[@name='throttle_scheduler_px4::ThrottleSchedulerPX4']")
 assert float(sched.findtext('motor_constant'))==1.781e-5
 # Byte-identical baseline. Other cases change only the listed XML scalar values.
 if case!='nominal':tree.write(sdf,encoding='utf-8',xml_declaration=True)
 original_model=ET.fromstring(before).find('model')
 def flatten(e,path=''):
  out={};path+='/'+e.tag+str(sorted(e.attrib.items()))
  # motor plugin names repeat, so enumerate children.
  out[path]=(e.text or '').strip()
  for i,c in enumerate(e):out.update(flatten(c,path+'/'+str(i)))
  return out
 a=flatten(original_model);b=flatten(ET.parse(sdf).getroot().find('model'))
 diffs=[k for k in a if a[k]!=b[k]]
 allowed=['motorConstant','timeConstantUp','timeConstantDown','rotorDragCoefficient','cda_x','cda_y','cda_z']
 assert all(any(k.endswith('/'+x+'[]') for x in allowed) for k in diffs),diffs
 report=json.loads((run/'manifest.json').read_text())
 fixed=['controller','controller.yaml','node.cpp','aero_thrust_altitude_controller.hpp','thrust_altitude_controller.hpp']
 assert all(sha(run/p)==report['files'][p] for p in fixed)
 report['files']['simulation/t022/model.sdf']=sha(sdf)
 report['scheduler_allocation_test']['physical_model_unchanged']=case=='baseline'
 report['model_mismatch']={'case':case,'plant_thrust_factor':kt,'plant_aero_factor':air,'plant_motor_tau_factor':tau,
  'source_model_sha256':hashlib.sha256(before).hexdigest(),'controller_fixed_hashes':{p:sha(run/p) for p in fixed},
  'changes':changed,'changed_xml_paths':diffs,'scheduler_mapping_unchanged':True,'perpendicular_overlay':.25,
  'scope':'SDF plant only; scheduler CT(J), command mapping, PX4 allocation and controller remain nominal. Aero scales body CdA and rotor drag forces; rolling-moment coefficient unchanged.'}
 (run/'manifest.json').write_text(json.dumps(report,indent=2))
 assert all(sha(run/k)==v for k,v in report['files'].items())
 (HERE/'case_runs').mkdir(exist_ok=True)
 (HERE/'case_runs'/f'{case}.txt').write_text(str(run)+'\n')
 print('Verified plant-only mismatch',case,kt,air,tau,flush=True)
 return run
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--mode',default='off');args=p.parse_args();prepare(args.mode)
