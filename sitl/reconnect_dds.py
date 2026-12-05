#!/usr/bin/env python3
"""Reconnect this project's SITL DDS transport only. Never arm or change mode."""
from pathlib import Path
import argparse
import datetime
import json
import hashlib
import shutil
import os
import re
import signal
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
PX4 = Path(os.environ.get('VELOCITY_PX4', Path.home()/'PX4-Autopilot'))
BIN = PX4/'build/px4_sitl_default/bin'
AGENT = Path(os.environ.get('VELOCITY_AGENT', Path.home()/'tracking_rate/dependencies/build-agent/MicroXRCEAgent'))
PROFILE = ROOT/'sitl/fastdds_udp.xml'

def call(name, *args):
    p = subprocess.run([str(BIN/('px4-'+name)), *args], text=True, capture_output=True, timeout=15)
    if p.returncode:
        raise RuntimeError(p.stdout+p.stderr)
    return p.stdout

def project_agents():
    result=[]
    for pid in subprocess.run(['pgrep','-x','MicroXRCEAgent'],capture_output=True,text=True).stdout.split():
        proc=Path('/proc')/pid
        try:
            values=dict(v.split('=',1) for v in proc.joinpath('environ').read_bytes().decode().split('\0') if '=' in v)
            if proc.joinpath('exe').resolve()==AGENT.resolve() and values.get('FASTRTPS_DEFAULT_PROFILES_FILE')==str(PROFILE):
                result.append(int(pid))
        except (FileNotFoundError,ProcessLookupError):
            pass
    return result

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--apply',action='store_true',help='Apply the prepared communication repair')
    parser.add_argument('--agent-status',action='store_true',help='Show this project Agent if running')
    parser.add_argument('--stop-agent',action='store_true',help='Stop only this project Agent; refuses Offboard')
    args=parser.parse_args()
    if args.agent_status:
        agents=project_agents()
        if not agents: raise SystemExit(1)
        print('Project Agent already running: '+','.join(map(str,agents)))
        logpath=ROOT/'sitl/agent.logpath'
        if logpath.exists(): print('Agent log: '+logpath.read_text().strip())
        print('After leaving Offboard: bash sitl/run.sh agent-stop')
        return
    run=Path((ROOT/'sitl/latest_run.txt').read_text().strip())
    pids=subprocess.run(['pgrep','-x','px4'],capture_output=True,text=True).stdout.split()
    if args.stop_agent and not pids:
        for pid in project_agents(): os.kill(pid,signal.SIGTERM)
        print('Project Agent stop requested; PX4 is not running.')
        return
    assert len(pids)==1, 'Exactly one PX4 SITL instance is required'
    proc=Path('/proc')/pids[0]
    assert proc.joinpath('exe').resolve()==(BIN/'px4').resolve(), 'Unexpected PX4 executable'
    assert proc.joinpath('cwd').resolve()==run.resolve(), 'PX4 is not this project run'
    status=call('listener','vehicle_status','-n','1')
    nav=int(re.search(r'^\s+nav_state: (\d+)',status,re.M)[1])
    arming=int(re.search(r'^\s+arming_state: (\d+)',status,re.M)[1])
    assert nav!=14, 'Exit Offboard before reconnecting transport'
    assert arming!=2 or nav==4, 'An armed SITL vehicle must already be in Hold'
    assert 'failsafe: False' in status, 'Existing failsafe must be resolved first'
    if args.stop_agent:
        for pid in project_agents(): os.kill(pid,signal.SIGTERM)
        print('Project Agent stop requested. PX4 mode was not changed.')
        return
    before=call('param','show','UXRCE_DDS_PTCFG')
    agents=project_agents()
    assert len(agents)<=1, 'Multiple project agents; inspect before reconnecting'
    report=dict(run=str(run),nav_before=nav,arming_before=arming,
                participant_parameter_before=before,agent_pids_before=agents,
                scope='DDS only; no arming, mode, motor or flight-control commands')
    if not args.apply:
        print(json.dumps(report,indent=2))
        print('Preflight passed. Use --apply to reconnect DDS.')
        return
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    report_file=run/('dds_reconnect_'+stamp+'.json')
    profile_copy=run/('dds_runtime_profile_'+stamp+'.xml')
    shutil.copy2(PROFILE,profile_copy)
    report.update(profile_copy=str(profile_copy),profile_sha256=hashlib.sha256(PROFILE.read_bytes()).hexdigest())
    report_file.write_text(json.dumps(report,indent=2))
    # Configure before reconnect: PX4 reads PTCFG when creating a session.
    call('param','set','UXRCE_DDS_PTCFG','2')
    call('uxrce_dds_client','stop')
    for pid in agents:
        os.kill(pid,signal.SIGTERM)
        for _ in range(50):
            if not Path('/proc',str(pid)).exists(): break
            time.sleep(.1)
        assert not Path('/proc',str(pid)).exists(), 'Old Agent did not terminate'
    env=dict(os.environ,ROS_DOMAIN_ID='86',ROS_LOCALHOST_ONLY='1',
             FASTRTPS_DEFAULT_PROFILES_FILE=str(PROFILE))
    log_path=run/('dds_agent_'+stamp+'.log')
    with log_path.open('w') as log:
        agent=subprocess.Popen([str(AGENT),'udp4','-p','8888'],env=env,
            stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    time.sleep(1)
    assert agent.poll() is None, 'Agent failed; see '+str(log_path)
    (ROOT/'sitl/agent.pid').write_text(str(agent.pid)+'\n')
    (ROOT/'sitl/agent.logpath').write_text(str(log_path)+'\n')
    report.update(agent_pid=agent.pid,agent_log=str(log_path),profile=str(PROFILE))
    report_file.write_text(json.dumps(report,indent=2))
    call('uxrce_dds_client','start','-t','udp','-p','8888')
    deadline=time.monotonic()+30
    while True:
        client_status=call('uxrce_dds_client','status')
        if 'Running, connected' in client_status and 'timesync converged: true' in client_status: break
        if time.monotonic()>=deadline:
            report['client_status_after']=client_status
            report_file.write_text(json.dumps(report,indent=2))
            raise RuntimeError('DDS synchronization timeout; inspect '+str(log_path))
        time.sleep(1)
    report['client_status_after']=client_status
    report['vehicle_status_after']=call('listener','vehicle_status','-n','1')
    report_file.write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
    print('Agent runs in background. Read its log at '+str(log_path))

if __name__=='__main__': main()
