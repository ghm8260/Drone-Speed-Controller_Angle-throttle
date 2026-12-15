#!/usr/bin/env python3
# Virtual RC for this package's localhost SITL only. Never arms or takes off.
from pathlib import Path
import sys,os,time,select,json
from pymavlink import mavutil
root=Path(__file__).resolve().parents[1]
run=Path((root/'sitl/latest_run.txt').read_text().strip()).resolve()
assert run.parent==(root/'sitl/runs').resolve()
manifest=json.loads((run/'manifest.json').read_text())
assert 'px4_sitl_default' in manifest['px4_binary']
link=mavutil.mavlink_connection('udpout:127.0.0.1:14680',source_system=254)
pwm=1000
print('SITL RC channel 8: OFF. Keep running. Enter o=Offboard ON, h=OFF/Hold, q=quit.')
try:
 while True:
  link.mav.rc_channels_override_send(1,1,1500,1500,1500,1500,1000,1000,1000,pwm)
  if select.select([sys.stdin],[],[],.02)[0]:
   command=sys.stdin.readline().strip().lower()
   if command=='o':pwm=2000;print('ON; confirm nav=14 / stage=3')
   elif command=='h':pwm=1000;print('OFF; PX4 selects Hold')
   elif command=='q':break
finally:link.close()
