function build_current_control_overview
% Current C++ architecture only. Library cannot run a flight simulation.
root=fileparts(fileparts(mfilename('fullpath')));
s=jsondecode(fileread(fullfile(root,'simulink_src','current_control_snapshot.json')));
c=s.parameters;
mdl='PX4_Current_Control_Overview';
if bdIsLoaded(mdl),close_system(mdl,0);end
load_system('simulink');
new_system(mdl,'Library');
set_param(mdl,'Lock','off','Description',sprintf( ...
    '구조 설명용 라이브러리. 수치 실행/코드 생성 모델이 아닙니다.\nC++ source snapshot: %s\nconfig/controller.yaml이 설정 원본입니다.',s.git_commit));
cache=fullfile(tempdir,'Px4_velocity_simulink');
Simulink.fileGenControl('set','CacheFolder',fullfile(cache,'cache'), ...
    'CodeGenFolder',fullfile(cache,'codegen'),'createDir',true);

% Four top-level blocks. Signals are conceptual bundles, not typed buses.
target=box(mdl,'Targets',[60 150 270 290],0,1, ...
    sprintf('목표 · 시작 조건\n추력 %.0f%% / 시작 고도 캡처',100*c.target_collective), ...
    '[0.94 0.95 0.97]', '설정 원본: config/controller.yaml. 안정된 Hold에서 enable하면 고도·기수·시작 위치를 캡처합니다.');
controller=box(mdl,'Offboard_Controller',[355 150 585 290],2,1, ...
    sprintf('Offboard 제어기\n고도 → 자세 · 총추력'), ...
    '[0.84 0.91 1.0]', 'ROS 2 C++ 외부 제어기. 가속의 주 입력은 목표 총추력입니다. 속도 PID로 목표 속도를 추종하는 구조가 아닙니다.');
plant=box(mdl,'PX4_and_T022',[670 150 900 290],1,1, ...
    sprintf('PX4 + T022 동역학\n자세 제어 · 모터 · 기체'), ...
    '[1.0 0.91 0.79]', 'PX4 내부 자세/각속도 제어 및 제어 배분을 유지합니다. Gazebo T022 물리 모델은 외부에서 실행됩니다.');
result=box(mdl,'Flight_Results',[985 150 1195 290],1,0, ...
    sprintf('비행 결과\n속도 · 고도 · 정지 거리'), ...
    '[0.86 0.95 0.88]', '관측/판정 항목만 표시합니다. 이 라이브러리에 실제 비행 로그나 시뮬레이터는 연결되어 있지 않습니다.');
note(mdl,'현재 제어기 한눈에 보기',[60 32],24);
note(mdl,'각 블록을 더블클릭하면 내부 흐름이 열립니다.',[60 83],13);
note(mdl,sprintf('총추력 %.0f%%  |  공력 보조 계수 %.0f%%  |  %.1f km 감속 / %.1f km 경계', ...
    100*c.target_collective,100*c.aero_perpendicular_force_scale,c.planned_brake_distance_m/1000,c.forward_distance_limit_m/1000),[60 440],13);
note(mdl,'구조 설명용 · PX4/Gazebo 실행 모델 아님 · 화살표는 여러 신호를 묶은 개념적 연결',[60 480],12);

% Target block interior: just two cards.
clearports(target);
box(target,'Configuration',[75 155 350 295],0,1, ...
    sprintf('YAML 설정\n총추력 %.0f%% · 전환 %.0f s\n감속 %.0f m · 경계 %.0f m',100*c.target_collective,c.transition_duration_s,c.planned_brake_distance_m,c.forward_distance_limit_m), ...
    '[0.94 0.95 0.97]', '단일 설정 원본은 config/controller.yaml입니다. 이 도식의 숫자는 생성 시점의 스냅샷이며 이 블록에서 값을 변경해도 ROS 2 제어기에 적용되지 않습니다.');
box(target,'Capture_Reference',[440 155 740 295],1,1, ...
    sprintf('시작 기준 캡처\n안정된 Hold → enable\n고도 · 기수 · 위치 저장'), ...
    '[0.84 0.91 1.0]', '실제 시작 판단은 node.cpp에서 상태 피드백을 사용합니다. offboard_priming_s 동안 heartbeat를 보낸 뒤 Offboard 전환을 요청합니다. 자동 시동/이륙은 하지 않습니다.');
port(target,'Out',1,[835 215 865 235]);
wire(target,'Configuration/1','Capture_Reference/1','설정');
wire(target,'Capture_Reference/1','Out1/1','목표 + 기준');
note(target,'QGC에서 원하는 고도로 이륙 → 안정된 Hold → enable',[75 48],19);
note(target,'capture_height_on_start=true: target_height_m 대신 진입 시 고도를 기준으로 사용',[75 355],12);

% Controller detail: four blocks, carries state in each conceptual bundle.
clearports(controller);
port(controller,'In',1,[25 170 55 190]);port(controller,'In',2,[25 255 55 275]);
port(controller,'Out',1,[1320 205 1350 225]);
box(controller,'Reference_and_Supervision',[125 135 365 305],2,1, ...
    sprintf('기준 · 보호 판단\n고도 / 거리 / 상태 검사\n가속 → 감속 → Hold'), ...
    '[0.91 0.93 0.97]',sprintf(['node.cpp: Stage / enable / mode confirmation.\n' ...
    '감속 계획 %.0f m, 거리 경계 %.0f m. 정지 거리 예산 부족 또는 보호 조건이면 조기 감속.\n' ...
    '고도 오차 감속 %.0f m, 중단 %.0f m. 보호 판단은 전체 단계에 적용됩니다.'],c.planned_brake_distance_m,c.forward_distance_limit_m,c.recovery_height_trigger_m,c.maximum_height_error_m));
box(controller,'Altitude_and_Disturbance',[425 135 665 305],1,1, ...
    sprintf('고도 · 외란 보상\n고도 P → 수직속도 PI\n수직 외란 추정'), ...
    '[0.84 0.91 1.0]',sprintf(['aero_thrust_altitude_controller.hpp: step().\n' ...
    '고도 오차로 수직속도 목표를 만들고 PI로 수직가속도를 계산합니다.\n' ...
    '수직 DOB: 모델/관측 잔차, 한계 ±%.1f m/s^2, 시정수 %.1f s.\n' ...
    '속도 우선 활성 시 적분/DOB 보상 경로는 달라지며, 감속 제어 여유 부족 시 DOB 갱신을 보류합니다.'],c.vertical_disturbance_limit_mps2,c.vertical_dob_tau_s));
box(controller,'Coordinated_Attitude_Thrust',[725 135 965 305],1,1, ...
    sprintf('자세 · 추력 협조 계산\n공력 / CT(J) 예측\n가속 목표 · 감속 목표'), ...
    '[0.84 0.91 1.0]',sprintf(['aero_thrust_altitude_controller.hpp: equilibrium(), recoveryGoal(), step().\n' ...
    '목표 총추력과 수직가속도 요구에 맞는 자세를 계산합니다.\n' ...
    '가속: 속도 이득 예측으로 불필요한 고도 사용을 제한합니다.\n' ...
    '감속: 미래 속도 %.2f s 및 도달 가능한 추력 범위 %.2f s를 고려하여 목표 자세를 제한합니다.\n' ...
    '공력 보조 축소 %.2f, CT(J) 모델 반영.'],c.braking_velocity_preview_s,c.braking_thrust_horizon_s,c.aero_perpendicular_force_scale));
box(controller,'Transition_and_Output',[1025 135 1265 305],1,1, ...
    sprintf('전환 · Offboard 출력\n추력 / 자세 변화율 제한\n동적 추력 하한 · Hold 인계'), ...
    '[0.86 0.95 0.88]',sprintf(['step() + node.cpp publisher.\n' ...
    '추력 상한 %.2f. 감속 고속 하한 %.2f, 모터 여유/자세 추종에 따라 협조 제어.\n' ...
    'q_d=[w,x,y,z], thrust_body=[0,0,-u] (PX4 FRD).\n' ...
    '정지/고도/자세 안정 조건을 만족하면 Hold를 요청하고 실제 모드 전환을 확인합니다.\n' ...
    'Heartbeat 및 모드 요청도 ROS 2 adapter에서 송신합니다.'],c.thrust_max,c.braking_floor_collective));
wire(controller,'In1/1','Reference_and_Supervision/1','목표');
wire(controller,'In2/1','Reference_and_Supervision/2','상태');
wire(controller,'Reference_and_Supervision/1','Altitude_and_Disturbance/1','');
wire(controller,'Altitude_and_Disturbance/1','Coordinated_Attitude_Thrust/1','');
wire(controller,'Coordinated_Attitude_Thrust/1','Transition_and_Output/1','');
wire(controller,'Transition_and_Output/1','Out1/1','명령');
% Use Korean label for command.
h=get_param([controller '/Out1'],'LineHandles');set_param(h.Inport,'Name','명령');
note(controller,'Offboard 제어기 내부',[125 32],23);
note(controller,'주 입력은 총추력입니다. 고도 유지와 감속을 위해 자세와 추력을 함께 조절합니다.',[125 79],13);
note(controller,'화살표에는 목표 · 현재 상태 · 제어 단계가 함께 전달됩니다. 보호/제어 여유 판단은 전체 계산에 적용됩니다.',[125 365],12);
note(controller,sprintf('실행 주기 %.0f Hz  |  고도 오차 %.0f m에서 감속 / %.0f m에서 Offboard 중단', ...
    1/c.control_period_s,c.recovery_height_trigger_m,c.maximum_height_error_m),[125 407],12);

% Inner PX4 loops and unchanged plant.
clearports(plant);
port(plant,'In',1,[25 195 55 215]);port(plant,'Out',1,[1260 195 1290 215]);
box(plant,'PX4_Attitude_Rate',[120 125 350 285],2,1, ...
    sprintf('PX4 자세 · 각속도 제어\nq_d → 각속도 → 토크\nOffboard / Hold 전환'), ...
    '[1.0 0.91 0.79]', '기존 PX4 내부 제어기. Offboard에서는 외부 자세/추력 지령을 사용합니다. Hold 복귀 후 PX4 위치·속도 제어가 다시 목표를 만듭니다. 센서/추정 상태 피드백으로 닫힌 루프를 구성합니다.');
box(plant,'Allocation_and_Motors',[410 125 640 285],1,1, ...
    sprintf('제어 배분 · 추진기\n총추력 + 토크 → 각 모터\n모터 지연 · CT(J)'), ...
    '[1.0 0.91 0.79]', 'PX4 allocator가 각 모터 명령을 계산하고 Gazebo 추진기 모델이 실제 힘을 생성합니다. 총추력 85%는 각 모터 85% 제한을 뜻하지 않습니다. 실제 actuator_motors 및 allocation 상태를 Offboard로 반환합니다.');
box(plant,'T022_Dynamics',[700 125 930 285],1,1, ...
    sprintf('T022 동역학 · 센서\n추진력 + 공기력 + 중력\n위치 · 속도 · 자세'), ...
    '[1.0 0.91 0.79]',sprintf(['Gazebo T022 물리 모델은 변경하지 않습니다.\n' ...
    '현재 실험의 공력 보조 축소 계수 %.2f 유지. 모든 항력을 %.0f%%로 줄인다는 뜻이 아닙니다.\n' ...
    '이 블록은 개념도이며 실제 SDF/물리 엔진 구현을 포함하지 않습니다.'],c.aero_perpendicular_force_scale,100*c.aero_perpendicular_force_scale));
box(plant,'State_and_DDS',[990 125 1220 285],1,1, ...
    sprintf('상태 · 제어 여유 반환\n상태 추정 + 모터 상태\nDDS → ROS 2'), ...
    '[0.86 0.95 0.88]', '위치·속도·자세·각속도 및 nav/land 상태, actuator_motors, control_allocator_status를 전달합니다. 모터/제어 배분 정보는 EKF 추정값이 아니라 PX4 제어 상태입니다.');
wire(plant,'In1/1','PX4_Attitude_Rate/1','q_d / u');
wire(plant,'PX4_Attitude_Rate/1','Allocation_and_Motors/1','');
wire(plant,'Allocation_and_Motors/1','T022_Dynamics/1','');
wire(plant,'T022_Dynamics/1','State_and_DDS/1','');
wire(plant,'State_and_DDS/1','Out1/1','상태');
feedback(plant,'State_and_DDS',1,'PX4_Attitude_Rate',2,370,'PX4 내부 피드백 (센서 · 추정 상태)');
note(plant,'PX4 + Gazebo T022',[120 28],23);
note(plant,'기존 PX4 내부 제어를 거쳐 모터와 기체를 움직입니다.',[120 74],13);
note(plant,'개념적 묶음: 제어 배분 상태도 반환됩니다. 실제 배선과 수치 계산은 PX4/Gazebo에서 수행합니다.',[120 435],12);

clearports(result);
port(result,'In',1,[25 185 55 205]);
box(result,'Observations',[145 100 555 310],1,0, ...
    sprintf('로그에서 확인할 항목\n최대 속도 / 가속 시간\n기준 고도 대비 오차\n감속 시작 / 최종 정지 거리\n모터 여유 / 정상 Hold 복귀'), ...
    '[0.86 0.95 0.88]', 'ROS 2 상태 로그와 PX4 ULog로 검증합니다. 이 도식은 시험 결과를 생성하지 않습니다.');
wire(result,'In1/1','Observations/1','상태');
note(result,'비행 결과 확인',[145 35],23);

wire(mdl,'Targets/1','Offboard_Controller/1','목표');
wire(mdl,'Offboard_Controller/1','PX4_and_T022/1',sprintf('q_d\nthrust_body'));
wire(mdl,'PX4_and_T022/1','Flight_Results/1','상태');
feedback(mdl,'PX4_and_T022',1,'Offboard_Controller',2,375, ...
    '상태 피드백: 고도 · 속도 · 자세 · 모터/제어 배분 상태');

set_param(mdl,'Location',[40 80 1450 760],'ZoomFactor','FitSystem');
systems={mdl,target,controller,plant,result};
for k=1:numel(systems),set_param(systems{k},'ZoomFactor','FitSystem');end
save_system(mdl,fullfile(root,[mdl '.slx']));
folder=fullfile(root,'verification','simulink');
if ~exist(folder,'dir'),mkdir(folder);end
print(['-s' mdl],'-dpng','-r140',fullfile(folder,'current_control_overview.png'));
print(['-s' controller],'-dpng','-r140',fullfile(folder,'current_controller_detail.png'));
print(['-s' plant],'-dpng','-r140',fullfile(folder,'current_dynamics_detail.png'));
close_system(mdl,0);
load_system(fullfile(root,[mdl '.slx']));
assert(strcmp(get_param(mdl,'BlockDiagramType'),'library'));
assert(numel(find_system(mdl,'SearchDepth',1,'Type','Block'))==4);
assert(numel(find_system([mdl '/Offboard_Controller'],'SearchDepth',1,'BlockType','SubSystem'))==5);
ports=get_param([mdl '/Offboard_Controller'],'PortHandles');
assert(all(cell2mat(get_param(ports.Inport,'Line'))~=-1));
for k=1:numel(systems)
    lines=find_system(systems{k},'FindAll','on','SearchDepth',1,'Type','line');
    for j=1:numel(lines)
        src=get_param(lines(j),'SrcPortHandle');
        dst=get_param(lines(j),'DstPortHandle');
        assert(src~=-1 && ~isempty(dst) && all(dst~=-1),'Dangling architecture connection');
    end
end
report=struct('model',mdl,'kind','Non-executable architecture library', ...
    'top_level_blocks',4,'loaded_after_save',true,'snapshot_commit',s.git_commit, ...
    'controller_sources_changed',false,'numerical_equivalence_tested',false);
fid=fopen(fullfile(folder,'current_overview_verification.json'),'w','n','UTF-8');
fprintf(fid,'%s\n',jsonencode(report,'PrettyPrint',true));fclose(fid);
close_system(mdl,0);
fprintf('OVERVIEW_CREATED=%s\n',fullfile(root,[mdl '.slx']));
end

function p=box(parent,name,pos,ni,no,label,color,description)
p=[parent '/' name];
add_block('built-in/SubSystem',p,'Position',pos,'BackgroundColor',color, ...
    'FontName','Malgun Gothic','FontSize','14','ShowName','off','Description',description);
for k=1:ni,port(p,'In',k,[30 50+60*k 60 70+60*k]);end
for k=1:no,port(p,'Out',k,[500 50+60*k 530 70+60*k]);end
set_param(p,'MaskDisplay',['disp(''' strrep(label,newline,'\n') ''')'], ...
    'MaskIconOpaque','opaque','MaskIconFrame','on','MaskIconUnits','normalized', ...
    'OpenFcn','open_system(gcb,''force'')');
note(p,description,[100 40],13);
set_param(p,'ZoomFactor','FitSystem');
end
function port(p,kind,n,pos)
add_block(['simulink/Ports & Subsystems/' kind '1'],[p '/' kind num2str(n)], ...
    'Port',num2str(n),'Position',pos,'ShowName','off','FontName','Malgun Gothic','FontSize','11');
end
function clearports(p)
blocks=find_system(p,'SearchDepth',1,'Type','Block');
for i=2:numel(blocks),delete_block(blocks{i});end
anns=find_system(p,'FindAll','on','SearchDepth',1,'Type','annotation');
for i=1:numel(anns),delete(anns(i));end
end
function h=wire(p,a,b,label)
h=add_line(p,a,b,'autorouting','on');
set_param(h,'Name',label,'FontName','Malgun Gothic','FontSize','11');
end
function feedback(p,src,sp,dst,dp,y,label)
a=get_param([p '/' src],'PortHandles');b=get_param([p '/' dst],'PortHandles');
pa=get_param(a.Outport(sp),'Position');pb=get_param(b.Inport(dp),'Position');
h=add_line(p,sprintf('%s/%d',src,sp),sprintf('%s/%d',dst,dp),'autorouting','on');
set_param(h,'Points',[pa;pa(1)+30 pa(2);pa(1)+30 y;pb(1)-35 y;pb(1)-35 pb(2);pb], ...
    'Name','','FontName','Malgun Gothic','FontSize','12');
note(p,label,[pb(1)+60 y+14],12);
end
function note(p,t,pos,sz)
a=Simulink.Annotation(p,t);a.Position=pos;a.FontName='Malgun Gothic';a.FontSize=sz;
end
