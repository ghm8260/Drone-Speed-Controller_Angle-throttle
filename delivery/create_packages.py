#!/usr/bin/env python3
"""Create source-only handoff trees from explicit allowlists; no hardware actions."""
from pathlib import Path
import shutil,json,subprocess,hashlib
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'delivery/staging'
PX=Path('/home/ghm8260/PX4-Autopilot')
MODEL=Path('/home/ghm8260/tracking/project/simulation')
CORE=ROOT/'verification/aero_support25'
def write(root,name,text):
 p=root/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(text)
 if p.suffix=='.sh':p.chmod(0o755)
def cp(src,dst):
 dst.parent.mkdir(parents=True,exist_ok=True)
 if src.is_dir():shutil.copytree(src,dst,dirs_exist_ok=True,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
 else:shutil.copy2(src,dst)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
version={'source_commit':subprocess.check_output(['git','-C',str(ROOT),'rev-parse','HEAD'],text=True).strip(),
 'source_branch':'feature/coordinated-transition-dob','source_has_delivery_changes':True,
 'px4_commit':subprocess.check_output(['git','-C',str(PX),'rev-parse','HEAD'],text=True).strip(),
 'px4_describe':subprocess.check_output(['git','-C',str(PX),'describe','--always','--tags'],text=True).strip(),
 'agent_reference_commit':'57d086216d01ec43121845d385894a25987f8a2c',
 'ubuntu':'22.04','ros':'Humble','gazebo':'Harmonic / libgz-sim8 8.14.0',
 'core_sha256':{p.name:sha(p) for p in (CORE/'controller').glob('*.hpp')},
 'hardware_flight_validated':False,'physical_rc_radio_validated':False}
for kind in ['controller','simulation']:
 root=OUT/('T022_'+kind+'_handoff');root.mkdir(parents=True,exist_ok=True)
 cp(CORE/'controller',root/'controller')
 for entry in ['src','CMakeLists.txt','package.xml']:
  cp(CORE/'ros2/velocity_offboard'/entry,root/'ros2/velocity_offboard'/entry)
 f=root/'ros2/velocity_offboard/CMakeLists.txt'
 f.write_text(f.read_text().replace('/../../../../config/controller.yaml','/../../config/controller.yaml'))
 cp(ROOT/'config/controller.yaml',root/'config/controller.yaml')
 cp(ROOT/'sitl/generated/px4_msgs',root/'interfaces/px4_msgs')
 cp(ROOT/'sitl/generated/interface_manifest.json',root/'interfaces/interface_manifest.json')
 cp(PX/'src/modules/uxrce_dds_client/dds_topics.yaml',root/'interfaces/dds_topics.reference.yaml')
 write(root,'versions.json',json.dumps(version,indent=2))
 write(root,'scripts/env.sh',r"""#!/usr/bin/env bash
# Source this in each new terminal. No processes or mode commands are started.
export VELOCITY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -f "$VELOCITY_ROOT/install/local_setup.bash" ]]; then source "$VELOCITY_ROOT/install/local_setup.bash"; fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-86}" ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export LD_LIBRARY_PATH="$VELOCITY_ROOT/deps/agent/install/lib:${LD_LIBRARY_PATH:-}"
export ROS_LOG_DIR="$VELOCITY_ROOT/logs/ros"
mkdir -p "$ROS_LOG_DIR"
cd "$VELOCITY_ROOT"
""")
 write(root,'scripts/build_controller.sh',r"""#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
colcon --log-base "$VELOCITY_ROOT/build/colcon_log" build \
 --base-paths "$VELOCITY_ROOT/ros2" "$VELOCITY_ROOT/interfaces/px4_msgs" \
 --build-base "$VELOCITY_ROOT/build/ros" --install-base "$VELOCITY_ROOT/install" \
 --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
""")
 write(root,'scripts/build_agent.sh',r"""#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
mkdir -p "$VELOCITY_ROOT/deps"
agent_src="$VELOCITY_ROOT/deps/agent/source"
if [[ ! -d "$agent_src/.git" ]]; then
 git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$agent_src"
 git -C "$agent_src" checkout --detach 57d086216d01ec43121845d385894a25987f8a2c
fi
[[ "$(git -C "$agent_src" rev-parse HEAD)" == 57d086216d01ec43121845d385894a25987f8a2c ]]
cmake -S "$agent_src" -B "$VELOCITY_ROOT/deps/agent/build" \
 -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$VELOCITY_ROOT/deps/agent/install"
cmake --build "$VELOCITY_ROOT/deps/agent/build" -j2
cmake --install "$VELOCITY_ROOT/deps/agent/build"
""")
 write(root,'scripts/run_controller.sh',r"""#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
config="${1:?Pass an explicit reviewed YAML path; see README_KO.txt}"
[[ -f "$config" ]]
ros2 run velocity_offboard controller --ros-args --params-file "$config" -p use_sim_time:=false
""")
 write(root,'scripts/install_ros_humble.sh',r"""#!/usr/bin/env bash
# Optional one-time installer; never run automatically by build/run scripts.
set -eo pipefail
source /etc/os-release
[[ "$VERSION_ID" == 22.04 ]] || { echo 'Ubuntu 22.04 required'; exit 1; }
sudo apt update
sudo apt upgrade -y
sudo apt install -y locales curl software-properties-common ca-certificates
sudo locale-gen en_US.UTF-8
export LANG=en_US.UTF-8
sudo add-apt-repository -y universe
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
 ros_source_tag=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
 curl -fL -o /tmp/t022-ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ros_source_tag}/ros2-apt-source_${ros_source_tag}.jammy_all.deb"
 sudo dpkg -i /tmp/t022-ros2-apt-source.deb
 sudo apt update
fi
sudo apt install -y ros-humble-ros-base ros-humble-rmw-fastrtps-cpp \
 ros-humble-rosidl-default-generators python3-colcon-common-extensions \
 python3-yaml python3-pexpect python3-pip build-essential cmake git libasio-dev libtinyxml2-dev libssl-dev
""")
 # No x86 binaries, build cache, credentials, or unrelated projects are copied.
 if kind=='simulation':
  cp(MODEL/'t022',root/'sim/model_bundle/simulation/t022');cp(MODEL/'world.sdf',root/'sim/model_bundle/simulation/world.sdf')
  cp(CORE/'plugins',root/'sim/plugins');cp(ROOT/'sitl/fastdds_udp.xml',root/'sim/fastdds_udp.xml')
  probe=root/'sim/plugins/check_support25.cc'
  probe.write_text(probe.read_text().replace('../controller/','../../controller/'))
  paths=['src/modules/ekf2/EKF/estimator_interface.cpp','src/modules/simulation/gz_bridge/GZBridge.cpp','src/modules/simulation/gz_bridge/server.config','src/modules/uxrce_dds_client/dds_topics.yaml']
  write(root,'sim/px4-runtime.patch',subprocess.check_output(['git','-C',str(PX),'diff','--binary','--']+paths,text=True))
  write(root,'sim/gz-world.patch',subprocess.check_output(['git','-C',str(PX/'Tools/simulation/gz'),'diff','--binary'],text=True))
  write(root,'sim/env.sh',r"""#!/usr/bin/env bash
source "$(dirname "${BASH_SOURCE[0]}")/../scripts/env.sh"
export VELOCITY_PX4="${VELOCITY_PX4:-$VELOCITY_ROOT/deps/PX4-Autopilot}"
export VELOCITY_AGENT="${VELOCITY_AGENT:-$VELOCITY_ROOT/deps/agent/install/bin/MicroXRCEAgent}"
export FASTRTPS_DEFAULT_PROFILES_FILE="$VELOCITY_ROOT/sim/fastdds_udp.xml"
export GZ_IP=127.0.0.1 GZ_PARTITION="${GZ_PARTITION:-t022_delivery}"
""")
  write(root,'sim/fetch_px4.sh',r"""#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
[[ ! -e "$VELOCITY_PX4" ]] || { echo "Refusing to overwrite existing checkout: $VELOCITY_PX4"; exit 1; }
git clone https://github.com/PX4/PX4-Autopilot.git "$VELOCITY_PX4"
git -C "$VELOCITY_PX4" checkout --detach f051a9d4e75fb0abf2babc309a977c814f44fb37
git -C "$VELOCITY_PX4" submodule update --init --recursive
git -C "$VELOCITY_PX4" apply --check "$VELOCITY_ROOT/sim/px4-runtime.patch"
git -C "$VELOCITY_PX4" apply "$VELOCITY_ROOT/sim/px4-runtime.patch"
if [[ -s "$VELOCITY_ROOT/sim/gz-world.patch" ]]; then
 git -C "$VELOCITY_PX4/Tools/simulation/gz" apply --check "$VELOCITY_ROOT/sim/gz-world.patch"
 git -C "$VELOCITY_PX4/Tools/simulation/gz" apply "$VELOCITY_ROOT/sim/gz-world.patch"
fi
""")
  write(root,'sim/build.sh',r"""#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
bash "$VELOCITY_ROOT/scripts/build_controller.sh"
cmake -S "$VELOCITY_ROOT/sim/plugins" -B "$VELOCITY_ROOT/build/plugins" -DCMAKE_BUILD_TYPE=Release
cmake --build "$VELOCITY_ROOT/build/plugins" -j2
"$VELOCITY_ROOT/build/plugins/check_support25"
make -C "$VELOCITY_PX4" px4_sitl_default -j2
""")
print(OUT)
# Portable simulation preparation preserves original SDF and airframe mapping.
root=OUT/'T022_simulation_handoff'
base=(ROOT/'sitl/prepare.py').read_text()
a=base.index('def prepare():');b=base.index("if __name__ == '__main__':",a)
body=base[a:b]
a=body.index('    manifest = json.loads(');b=body.index('    model = ET.parse',a)
body=body[:a]+"    binary=PX4/'build/px4_sitl_default/bin/px4'\n    assert binary.is_file(), 'Build PX4 SITL first'\n    sim=ROOT/'sim/model_bundle/simulation'\n"+body[b:]
a=body.index('    for p in (SITL /');b=body.index('    stamp = ',a);body=body[:a]+body[b:]
body=body.replace("SITL / 'plugin_build'", "ROOT / 'build/plugins'")
body=body.replace("ROOT/'ros2/velocity_offboard/config/t022.yaml'","ROOT/'config/controller.yaml'")
body=body.replace("SITL/'install/velocity_offboard/lib/velocity_offboard/controller'","ROOT/'install/velocity_offboard/lib/velocity_offboard/controller'")
body=body.replace("SITL/'fastdds_udp.xml'","ROOT/'sim/fastdds_udp.xml'")
body=body.replace("    metadata = ","""    values.update(FD_FAIL_P=80,FD_FAIL_P_TTRI=.3,COM_RC_IN_MODE=0,
        RC_MAP_ROLL=1,RC_MAP_PITCH=2,RC_MAP_THROTTLE=3,RC_MAP_YAW=4,
        RC_MAP_FLTMODE=5,COM_FLTMODE1=4,RC_MAP_OFFB_SW=8,RC_OFFB_TH=.75,RC_CHAN_CNT=8)
    for i in range(1,9):
        values.update({f'RC{i}_MIN':1000,f'RC{i}_MAX':2000,f'RC{i}_TRIM':1500,f'RC{i}_REV':1})
    metadata = """)
body=body.replace("    # Keep copies of the controller", """    mav=run/'etc/init.d-posix/px4-rc.mavlink'
    mav.write_text(mav.read_text()+'\\nmavlink start -u 14680 -o 14681 -t 127.0.0.1 -m onboard -r 50000\\n')
    # Keep copies of the controller""")
preamble='''#!/usr/bin/env python3
from pathlib import Path
import os,json,hashlib,shutil,subprocess,datetime,math,xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parents[1];SITL=ROOT
PX4=Path(os.environ.get('VELOCITY_PX4',ROOT/'deps/PX4-Autopilot'))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
'''
write(root,'sim/prepare.py',preamble+body+'''
if __name__=='__main__':
 import sys
 {'prepare':prepare,'verify':verify}[sys.argv[1] if len(sys.argv)>1 else 'prepare']()
''')
write(root,'sim/run.sh',r'''#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
action="${1:-help}"
if [[ "$action" == agent ]]; then exec "$VELOCITY_AGENT" udp4 -p 8888; fi
if [[ "$action" == status ]]; then
 exec timeout 12s ros2 topic echo /velocity_offboard/status std_msgs/msg/String --once
fi
run="$(cat "$VELOCITY_ROOT/latest_run.txt")"
python3 "$VELOCITY_ROOT/sim/prepare.py" verify
export GZ_SIM_RESOURCE_PATH="$run/simulation" SDF_PATH="$run/simulation"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$run/plugins" T022_DYNAMICS_LOG_DIR="$run/dynamics"
case "$action" in
 gazebo) gz sim -r --render-engine-gui ogre "$run/simulation/world.sdf" 2>&1 | tee "$run/gazebo.log" ;;
 px4)
  if pgrep -x px4 >/dev/null; then echo 'PX4 already running';exit 1;fi
  for key in ${!PX4_@}; do unset "$key"; done
  export PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=default PX4_GZ_MODEL_NAME=T022_0
  export PX4_SYS_AUTOSTART=4071 PX4_SIMULATOR=gz PX4_SIM_MODEL=gz_velocity_t022
  cd "$run"
  "$VELOCITY_PX4/build/px4_sitl_default/bin/px4" -w "$run" -s etc/init.d-posix/rcS "$run/etc" 2>&1 | tee "$run/px4_console.log" ;;
 controller) "$run/controller" --ros-args --params-file "$run/controller.yaml" 2>&1 | tee "$run/controller.log" ;;
 rc) python3 "$VELOCITY_ROOT/sim/rc_switch.py" ;;
 *) echo 'Usage: bash sim/run.sh {agent|gazebo|px4|controller|rc|status}';exit 2 ;;
esac
''')
write(root,'sim/rc_switch.py',r'''#!/usr/bin/env python3
# Virtual RC for this package's localhost SITL only. Never arms or takes off.
from pathlib import Path
import sys,os,time,select,json
from pymavlink import mavutil
root=Path(__file__).resolve().parents[1]
run=Path((root/'latest_run.txt').read_text().strip()).resolve()
assert run.parent==(root/'runs').resolve()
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
''')
test=(ROOT/'verification/rc_switch/sitl_test.py').read_text()
test=test.replace('ROOT=Path(__file__).resolve().parents[2]','ROOT=Path(__file__).resolve().parents[1]')
test=test.replace("ROOT/'sitl'","ROOT/'sim'").replace("ROOT/'sitl/latest_run.txt'","ROOT/'latest_run.txt'")
test=test.replace("ROOT/'sitl/prepare.py'","ROOT/'sim/prepare.py'").replace("ROOT/'sitl/runs'","ROOT/'runs'")
test=test.replace("old=latest.read_bytes()","old=latest.read_bytes() if latest.exists() else None")
test=test.replace("finally:latest.write_bytes(old)","finally:\n if old is not None:latest.write_bytes(old)\n elif latest.exists():latest.unlink()")
write(root,'sim/verify_rc.py',test)
write(root,'sim/verify_rc.sh',r'''#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=91
python3 "$VELOCITY_ROOT/sim/verify_rc.py"
''')
for kind in ['controller','simulation']:
 root=OUT/('T022_'+kind+'_handoff')
 test=(ROOT/'verification/rc_switch/test_adapter.py').read_text().replace('ROOT=Path(__file__).resolve().parents[2]','ROOT=Path(__file__).resolve().parents[1]')
 test=test.replace("ROOT/'verification/aero_support25/install/velocity_offboard/lib/velocity_offboard/controller'","ROOT/'install/velocity_offboard/lib/velocity_offboard/controller'")
 write(root,'tests/test_adapter.py',test)
 cp(ROOT/'sitl/fastdds_udp.xml',root/'tests/fastdds_udp.xml')
 write(root,'tests/run_adapter.sh',r'''#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/../scripts/env.sh"
export ROS_DOMAIN_ID=87 FASTRTPS_DEFAULT_PROFILES_FILE="$VELOCITY_ROOT/tests/fastdds_udp.xml"
python3 "$VELOCITY_ROOT/tests/test_adapter.py"
''')
 config=(ROOT/'sitl/controller_config.py').read_text().replace("ROOT/'verification/aero_support25/ros2/velocity_offboard/src/node.cpp'","ROOT/'ros2/velocity_offboard/src/node.cpp'")
 write(root,'scripts/check_config.py',config)
 write(root,'scripts/check_interfaces.py',r'''from pathlib import Path
import sys,json,hashlib
root=Path(__file__).resolve().parents[1];px=Path(sys.argv[1])
manifest=json.loads((root/'interfaces/interface_manifest.json').read_text())
for name,item in manifest.items():
 p=px/'msg/versioned'/(name+'.msg')
 if not p.exists():p=px/'msg'/(name+'.msg')
 assert hashlib.sha256(p.read_bytes()).hexdigest()==item['sha256'],f'Message mismatch: {name}'
print('All bundled message definitions match this PX4 source.')
''')
# Installation and handoff documentation (UTF-8 text, no external document dependency).
import importlib.metadata
pymavlink_version=importlib.metadata.version('pymavlink')
common='''T022 자세·추력 Offboard 제어기 전달 패키지 — 2026-12-06 (KST)

운용 계약
- 수동 이륙 후 안정된 Hold에서 RC 스위치 OFF를 유지한다.
- rc_ready=1을 확인하고 스위치를 ON으로 바꾸면 PX4가 Offboard를 선택한다.
- 노드는 실제 nav_state=OFFBOARD 확인 뒤 기준 고도·위치·방향을 캡처하고 제어를 시작한다.
- 노드는 시동/이륙 명령이나 RC 모드에서 Offboard 진입 명령을 전송하지 않는다.
- OFF로 바꾸면 외부 자세·추력 출력을 중단하고 PX4가 선택한 모드를 존중한다.
- 정상 거리 감속은 Offboard 내에서 수행한 뒤 코드가 Hold를 요청한다.
- 자동 Hold 복귀 후 스위치 ON을 유지해도 자동 재시작하지 않는다.
- 다음 실행은 스위치 OFF → 안정된 Hold/rc_ready=1 → ON 순서다.
- RC 입력 상실, 유효하지 않은 채널, 피드백 상실 등은 제어 중지/Hold 요청 대상이다.
- 스위치 OFF에 의한 즉시 모드 변경은 커스텀 감속 완료와 다르다.

기본값 (시뮬레이션 기준)
추력 0.85, 공기력 예측 및 Gazebo 수직 공력 오버레이 25%, 전환 5초,
계획 감속 1700m / 전진 경계 2000m, 고도 조기 감속 5m / 제어 중지 10m.
기준 고도와 전진 거리 원점은 매 Offboard 진입 때 다시 캡처한다.
전진 거리는 시작 방향으로 투영한 거리이며 원형 지오펜스나 전체 이동 경로 길이가 아니다.
미세 진동/센서 잡음으로 작은 음의 전진 속도가 나타날 수 있다.

폴더 구조
controller/                제어 계산 헤더 2개 (이번 작업에서 알고리즘 변경 없음)
ros2/velocity_offboard/     ROS 2 노드와 CMake/package.xml
config/controller.yaml     사용자 설정 단일 원본, 변경 후 노드 재시작 필요
interfaces/px4_msgs/        시험한 PX4에서 추출한 ROS 메시지 소스
interfaces/interface_manifest.json  메시지 해시/버전/원래 출처
interfaces/dds_topics.reference.yaml  시험한 FC DDS 송수신 목록
scripts/                   환경 설정·빌드·설치 도구 (자동 시동/이륙 없음)
tests/                     합성 DDS 상태 전환 시험 (실제 FC 불사용)
evidence/                  검증 결과 및 한계
versions.json              소스 및 의존성 버전
SHA256SUMS                 전달 파일 무결성 목록

설정 파일은 제어기 시작 시 필수이며 기본값 누락/오타를 거부한다.
코드의 helper가 메시지 버전 접미사를 붙인다. 이름만 remap하여 다른 PX4 메시지와 연결하면 안 된다.
빌드된 x86_64 실행 파일은 포함하지 않는다. Raspberry Pi ARM64에서 소스 빌드한다.
Hailo/MATLAB/Simulink는 ROS 2 제어기 실행에 필요하지 않다.

검증 범위
ROS 2 합성 피드백 시험 + WSL Ubuntu22.04의 실제 PX4/Gazebo SITL.
RC_CHANNELS_OVERRIDE를 localhost에 넣어 PX4 input_rc → rc_update → manual_control → commander 경로를 시험한다.
물리 조종기/수신기의 RF 연결, Nora+ 실기, Pi5 ARM64 빌드·부하 시험은 아직 하지 않았다.
빈 OS의 온라인 설치 전체를 실제로 다시 수행한 것은 아니며, 외부 의존성 최초 설치에는 인터넷이 필요하다.

출처
https://docs.px4.io/main/en/flight_modes/offboard
https://docs.px4.io/main/en/middleware/uxrce_dds
https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
https://gazebosim.org/docs/harmonic/install_ubuntu/
'''
hardware='''설치 담당자용 — Raspberry Pi / 실제 PX4

1. 호환성 먼저 확인
CUAV Nora+에 설치된 PX4 버전은 미확인이다. QGC MAVLink Console에서 ver all 결과를 확보한다.
이 패키지의 메시지 기준: PX4 f051a9d4e75fb0abf2babc309a977c814f44fb37 (개발 버전).
이 버전을 실제 FC에 그대로 설치하라는 뜻이 아니다. 사용하려는 FC 펌웨어 소스와 비교한다.
  python3 scripts/check_interfaces.py /실제/FC/펌웨어/소스
다르면 FC에 맞는 px4_msgs와 노드 필드를 함께 이식하고 다시 시험한다.
PX4 실기 펌웨어에는 아래 DDS 출력이 필요하다:
 vehicle_attitude, vehicle_local_position, vehicle_status, vehicle_land_detected,
 vehicle_angular_velocity, actuator_motors, control_allocator_status, input_rc, vehicle_command_ack.
입력: offboard_control_mode, vehicle_attitude_setpoint, vehicle_command.
actuator_motors는 모터 명령값이며 실제 RPM 측정값이 아니다.

2. 설치 / 빌드 (Ubuntu22.04 ARM64에서 수행)
  cd ~/T022_controller_handoff
  bash scripts/install_ros_humble.sh
  bash scripts/build_agent.sh
  bash scripts/build_controller.sh
  source scripts/env.sh
  python3 scripts/check_config.py
  ros2 pkg executables velocity_offboard
ARM64 바이너리는 이 컴퓨터에서 생성된다. WSL 빌드 산출물을 복사하지 않는다.
Pi5의 Ubuntu22.04 이미지는 Ubuntu 공식 Pi5 지원 이미지와 차이가 있을 수 있다.
이미 사용 중인 이미지의 USB/커널/전원 동작을 별도로 확인한다.

3. 실제 통신 연결
현재 사용자 연결은 FC USB-C ↔ Pi USB-A이나, 표준 PX4에서 이 포트에 Agent를 실행하는 것만으로 DDS가 되지 않는다.
권장: TELEM2 ↔ 3.3V USB-UART 어댑터 ↔ Pi. TX/RX 교차, GND 연결, 전원 핀은 별도 검토.
USB-only 요구라면 별도 PX4 USB DDS 지원 또는 MAVLink 어댑터 구현이 필요하다. 이 패키지는 구현하지 않았다.
TELEM2를 점유한 MAVLink 인스턴스만 해제하고 UXRCE_DDS_CFG=TELEM2, SER_TEL2_BAUD=921600,
UXRCE_DDS_DOM_ID=86, UXRCE_DDS_PTCFG=1, UXRCE_DDS_SYNCT=1을 설정한다.
이름/지원 여부는 실제 펌웨어로 확인한다. namespace는 기본 /fmu 사용.
Windows QGC는 별도의 MAVLink 연결이 필요하다.

4. 조종기 설정
기본 채널 8, OFF는 PWM<=1200, ON은 PWM>=1800, 중간값은 유효한 시작 명령이 아니다.
실제 PX4의 RC_MAP_OFFB_SW를 같은 채널로 매핑한다 (설치 버전 파라미터 이름 확인).
정방향 1000~2000 보정 기준 RC_OFFB_TH=0.75이며 ON endpoint 2000, OFF endpoint 1000을 사용한다.
기본 비행 모드 스위치의 복귀 모드는 Hold로 설정한다. 시뮬레이션은 채널5 최저 구간=Hold.
실제 RC 보정/다른 채널 배치를 무조건 시뮬레이션 값으로 덮어쓰지 않는다.
이 구현은 RC 스위치의 raw PWM과 실제 PX4 nav_state를 모두 확인한다.
조종기의 채널 반전/펌웨어 RC 우선순위를 포함하여 매핑을 확인한다.

5. 실기 설정 분리
config/controller.yaml은 T022 SITL 프로파일이다. 실기 비행용 검증 완료 설정이 아니다.
호버 추력 0.188, 질량/CT(J)/항력/모터 모델, 자세 속도/제동거리/고도 한계는 실제 기체로 확인해야 한다.
공기력 25%는 예측 모델 가정이며 실제 기체의 공기력을 변경하지 않는다.
SITL용 airframe, pitch 검출 값, EKF/Gazebo 패치를 실기 펌웨어에 그대로 적용하지 않는다.
실기용 YAML 사본을 만들고 검증 후 사용한다. 파일에는 모든 필수 키가 있어야 한다.

6. 재부팅 후 (설치/호환성/실기 설정 검토 완료 후)
터미널1:
  cd ~/T022_controller_handoff
  source scripts/env.sh
  ls -l /dev/serial/by-id/
  ./deps/agent/install/bin/MicroXRCEAgent serial --dev /dev/serial/by-id/실제_어댑터 -b 921600
  # 최초 1회 sudo usermod -aG dialout "$USER" 후 재로그인 필요.
터미널2:
  cd ~/T022_controller_handoff
  bash scripts/run_controller.sh "$HOME/T022_controller_handoff/config/실기검토완료.yaml"
터미널3:
  cd ~/T022_controller_handoff
  source scripts/env.sh
  timeout 12s ros2 topic echo /velocity_offboard/status std_msgs/msg/String --once
지상 통신 확인과 별도로 수동 이륙/Hold 후 feedback=1, rc_valid=1, rc_switch=0, rc_ready=1을 확인한다.
ON 후 nav=14, stage=3, command_active=1과 기준 고도 캡처 로그를 확인한다.
정상 감속은 stage=4, Hold 요청 대기는 stage=5, 실제 복귀 후 nav=4/stage=0이다.
진입 서비스 true 호출은 RC 모드에서 거절된다. false는 정상 감속 요청으로 계속 사용할 수 있다.
  ros2 service call /velocity_offboard/enable std_srvs/srv/SetBool '{data: false}'
급히 모드를 넘기려면 조종기 모드 선택을 사용한다. 정상 감속 완료와 동일하지 않다.
프로세스 종료만으로 정상 감속 완료를 보장하지 않는다.
'''
sim='''시뮬레이션 설치 담당자용 — 독립 T022 패키지

환경: WSL2 Ubuntu22.04 x86_64 + ROS2 Humble + Gazebo Harmonic (libgz-sim8 8.14.0), Windows QGC.
기존 ~/tracking, ~/tracking_rate, ~/Px4_velocity가 없어도 패키지 내부 모델/플러그인으로 준비된다.
처음 설치할 때 PX4/Agent/시스템 라이브러리는 인터넷에서 가져온다. 압축파일 자체가 OS 이미지나 오프라인 설치 매체는 아니다.

1. 파일 풀기 (예: 홈 디렉터리)
  cd ~
  tar -xzf /전달파일위치/T022_simulation_handoff.tar.gz
  cd ~/T022_simulation_handoff
  sha256sum -c SHA256SUMS

2. ROS / PX4 의존성
  bash scripts/install_ros_humble.sh
  bash sim/fetch_px4.sh
  bash deps/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx
fetch_px4.sh는 고정 커밋과 필요한 runtime/Gazebo/DDS 패치를 적용한다. 기존 checkout을 덮어쓰지 않는다.
WSL 재시작이 필요한 시스템 설치는 여기서 완료한 뒤 새 터미널을 연다.

3. Gazebo Harmonic
  sudo apt install -y curl lsb-release gnupg
  sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list
  sudo apt update
  sudo apt install -y gz-harmonic libgz-sim8-dev=8.14.0-1~jammy libgz-sim8=8.14.0-1~jammy
  python3 -m pip install --user pymavlink==PYMAVLINK_VERSION
플러그인 CMake는 시험한 8.14.0을 요구한다. 저장소에서 이 버전이 제공되지 않으면 설치 담당자가 동일 버전 제공 경로를 확보해야 한다.
EXACT 조건을 무작정 제거하여 다른 버전의 결과를 같은 검증 결과로 취급하지 않는다.

4. 빌드
  bash scripts/build_agent.sh
  bash sim/build.sh
  source sim/env.sh
  python3 scripts/check_interfaces.py "$VELOCITY_PX4"
  python3 scripts/check_config.py
  bash tests/run_adapter.sh

5. 자동 격리 회귀 시험 (소프트웨어 전용)
다른 PX4/Gazebo를 종료한 뒤:
  bash sim/verify_rc.sh
도메인91 / XRCE8891 / loopback MAVLink14591 / 고유 Gazebo partition을 사용한다.
이 명령만은 시험용 시뮬레이터에서 자동 이륙한다. 실제 기체 연결에 사용하는 명령이 아니다.
결과: sim/sitl_results.json, sim/latest_validation.txt 및 해당 runs 디렉터리.
RC 진입/해제/재진입, 1700m 계획 감속, 2000m 이내 정지, Hold 31초 관측을 검사한다.

6. 수동 시뮬레이션은 RUN_AFTER_REBOOT_KO.txt 순서로 실행한다.
'''.replace('PYMAVLINK_VERSION',pymavlink_version)
run='''재부팅 후 수동 시뮬레이션 — 모든 명령은 WSL Ubuntu22.04에서 실행
최초 설치/빌드를 마쳤다는 전제. 예시 압축 해제 위치 ~/T022_simulation_handoff.

터미널1: 새 실행 스냅샷 준비 + Agent
  cd ~/T022_simulation_handoff
  source sim/env.sh
  python3 sim/prepare.py prepare
  bash sim/run.sh agent
이 단계에서 이전 PX4/Gazebo가 실행 중이면 준비를 중단한다.

터미널2: Gazebo
  cd ~/T022_simulation_handoff
  bash sim/run.sh gazebo
T022 모델이 표시되는지 확인.

터미널3: PX4 SITL
  cd ~/T022_simulation_handoff
  bash sim/run.sh px4
PX4 콘솔이 나온 뒤 다음 터미널 진행.

터미널4: 가상 조종기 (지속 실행)
  cd ~/T022_simulation_handoff
  bash sim/run.sh rc
처음에는 채널8 OFF. 이 터미널에서 o + Enter=ON, h + Enter=OFF/Hold.
이는 PC 키 입력을 가상 RC PWM으로 변환해 실제 PX4 RC 경로를 거치는 시험 도구다.
실기에서는 물리 조종기/수신기가 이를 대신하므로 이 도구를 실행하지 않는다.

터미널5: 제어기
  cd ~/T022_simulation_handoff
  bash sim/run.sh controller
시작 상태는 stage=0. 시동/이륙은 하지 않는다.

Windows QGC:
PX4 SITL의 MAVLink UDP 링크(기본 GCS 수신14550)에 연결한다.
WSL mirrored/NAT 네트워크에 따라 Windows 방화벽 및 호스트 전달 설정이 다르다.
연결 안 되면 PX4 콘솔 mavlink status와 Windows QGC UDP 설정을 확인한다.
수동 이륙 후 원하는 고도에서 Hold. 가상 RC 스틱은 중립이며 초기 비행 모드 슬롯은 Hold.

터미널6: 상태
  cd ~/T022_simulation_handoff
  bash sim/run.sh status
feedback=1, rc_valid=1, rc_switch=0, rc_ready=1을 확인.
터미널4에서 o + Enter → nav=14/stage=3/command_active=1, 기준 고도 캡처 확인.
1700m에서 stage=4 감속 → stage=5 Hold 요청 → nav=4/stage=0.
ON을 유지하면 재시작하지 않는다.
재시험: 터미널4 h + Enter → 안정된 Hold/rc_ready=1 → o + Enter.
중간 해제: h + Enter는 즉시 PX4 Hold 선택이며 커스텀 정상 감속 완료를 기다리지 않는다.
QGC에서 다른 모드를 선택하면 외부 제어기가 그 모드를 다시 Offboard로 바꾸지 않는다.

종료:
Hold/착륙을 확인하고 제어기 종료(Ctrl+C), PX4 콘솔 shutdown, Gazebo 종료, RC/Agent 종료.
RC 도구를 비행 중 먼저 종료하면 RC 상실 보호가 동작한다.

설정:
config/controller.yaml 변경 → 노드 중지 → 시뮬레이터 중지 → 새 prepare 순서.
시험 스냅샷의 설정을 실행 도중 수정하지 않는다. 설정은 노드 시작 시 읽는다.
'''
for kind in ['controller','simulation']:
 root=OUT/('T022_'+kind+'_handoff')
 write(root,'README_KO.txt',common)
 write(root,'INSTALL_KO.txt',hardware if kind=='controller' else sim)
 write(root,'RUN_AFTER_REBOOT_KO.txt',hardware if kind=='controller' else run)
 write(root,'THIRD_PARTY.txt','PX4 메시지 및 의존성: PX4-Autopilot의 라이선스 적용. eProsima Agent/Gazebo는 별도 upstream 라이선스 적용.\nT022 모델과 사용자 제어기 소스의 권한은 원 권리자에게 있으며 이 전달 패키지가 공개 재배포 허가를 새로 부여하지 않습니다.\n원본 소스의 저작권/라이선스 주석을 보존했습니다.\n')
