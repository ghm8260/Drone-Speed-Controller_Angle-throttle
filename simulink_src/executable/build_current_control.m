function build_current_control
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
src=fileparts(mfilename('fullpath'));addpath(src);
schema=px4_current_setup('');
mdl='PX4_Current_Control';
if bdIsLoaded(mdl),close_system(mdl,0);end
load_system('simulink');new_system(mdl,'Model');
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','PV_dt', ...
    'StopTime','90','ReturnWorkspaceOutputs','on','SaveTime','on','SaveOutput','off', ...
    'SignalLogging','off','SimulationMode','normal');
set_param(mdl,'PostLoadFcn','addpath(fullfile(fileparts(get_param(bdroot,''FileName'')),''simulink_src'',''executable'')); px4_current_setup(bdroot);', ...
    'InitFcn','px4_current_setup(bdroot);','Description', ...
    'Executable current C++ controller. Reduced-order test plant, not PX4/Gazebo. Stops at handover-ready or invalid controller output.');
a=box(mdl,'Targets',[55 155 270 300],0,1,sprintf('목표 · 시험 조건\nYAML 설정 / 시작 기준'),'[0.94 0.95 0.97]');
b=box(mdl,'Current_CPP_Controller',[365 155 610 300],2,1,sprintf('현재 C++ 제어기\n고도 · 외란 · 협조 제어'),'[0.84 0.91 1.0]');
c=box(mdl,'Reduced_Dynamics',[715 155 960 300],1,1,sprintf('T022 기반 간략 동역학\n자세 / 모터 지연 + 운동'),'[1.0 0.91 0.79]');
e=box(mdl,'Results',[1055 155 1270 300],1,0,sprintf('결과 · 종료 조건\n속도 / 고도 / 인계 준비'),'[0.86 0.95 0.88]');
% Inputs.
add_block('simulink/Sources/Constant',[a '/Request'],'Value','PV_request','Position',[70 90 220 130]);
add_block('simulink/Sources/Step',[a '/Reset_Once'],'Time','PV_dt','Before','1','After','0','SampleTime','PV_dt','Position',[70 190 100 220]);
add_block('simulink/Sources/Constant',[a '/External_Recovery'],'Value','0','Position',[70 250 100 280]);
add_block('simulink/Sources/Constant',[a '/Initial_Collective'],'Value','PV_initial_u','Position',[70 310 165 340]);
add_block('simulink/Sources/Constant',[a '/Local_Supervisor'],'Value','1','Position',[70 370 100 400]);
add_block('simulink/Signal Routing/Mux',[a '/Reset_Recovery_Init_Auto'],'Inputs','4','Position',[290 190 295 400]);
for k=1:4
 names={'Reset_Once','External_Recovery','Initial_Collective','Local_Supervisor'};
 wire(a,[names{k} '/1'],sprintf('Reset_Recovery_Init_Auto/%d',k),'');
end
add_block('simulink/Signal Routing/Mux',[a '/Request_and_Events'],'Inputs','2','Position',[390 120 395 330]);
wire(a,'Request/1','Request_and_Events/1','thrust xyz / h / yaw');
wire(a,'Reset_Recovery_Init_Auto/1','Request_and_Events/2','reset / recover / initial u / auto');
wire(a,'Request_and_Events/1','Out1/1','');
set_param([a '/Out1'],'Position',[480 215 510 235]);
note(a,'YAML의 137개 설정을 그대로 읽습니다.',[70 25],17);
note(a,'시작 시 간략 기체의 고도·기수를 캡처합니다. QGC/DDS 모드 전환은 이 시험에 포함하지 않습니다.',[70 460],12);
% Controller core is a real compiled S-function, not placeholder math.
set_param([b '/In1'],'Position',[30 120 60 140]);set_param([b '/In2'],'Position',[30 245 60 265]);
add_block('simulink/Signal Routing/Demux',[b '/Request_and_Events'],'Outputs','[5 4]','Position',[95 210 100 300]);
wire(b,'In2/1','Request_and_Events/1','');

add_block('simulink/User-Defined Functions/S-Function',[b '/AeroController_CPP'], ...
    'FunctionName','px4_current_core','Parameters','PV_config','Position',[175 115 440 310], ...
    'FontName','Malgun Gothic','FontSize','13');
% Actual source can be inspected directly by double-clicking the calculation block.
set_param([b '/AeroController_CPP'],'OpenFcn', ...
    'edit(fullfile(fileparts(get_param(bdroot,''FileName'')),''verification'',''aero_support25'',''controller'',''aero_thrust_altitude_controller.hpp''));', ...
    'Description','Actual AeroController::reset/step/beginRecovery compiled unchanged. PWork retains integrators/observers; output evaluation is transactional; mdlUpdate commits once.');
wire(b,'In1/1','AeroController_CPP/1','state');
wire(b,'Request_and_Events/1','AeroController_CPP/2','request');
wire(b,'Request_and_Events/2','AeroController_CPP/3','events');
set_param([b '/Out1'],'Position',[1050 125 1080 145]);
wire(b,'AeroController_CPP/1','Out1/1','');
add_block('simulink/Signal Routing/Goto',[b '/Log_Control'],'GotoTag','PV_ControllerTrace','TagVisibility','global','Position',[540 180 720 210]);
add_block('simulink/Signal Routing/Goto',[b '/Log_Stage'],'GotoTag','PV_LocalStage','TagVisibility','global','Position',[540 265 720 295]);
wire(b,'AeroController_CPP/1','Log_Control/1','');
wire(b,'AeroController_CPP/2','Log_Stage/1','');
groups={{'Altitude_DOB',{'vertical_speed_sp','acceleration_up_sp','vertical_disturbance_mps2'},'고도 · 외란 보상 결과'}, ...
    {'Coordination',{'compensated_collective','coordination_scale','braking_floor','braking_authority_scale'},'추력 · 협조 제어 결과'}, ...
    {'Distance_Handover',{'remaining_distance_m','stopping_distance_m','handover_ready','error'},'거리 · 인계 준비 결과'}};
for k=1:3
 g=groups{k}; sub=box(b,g{1},[520 365+110*(k-1) 850 440+110*(k-1)],1,0,g{3},'[0.91 0.94 0.99]');
 idx=cellfun(@(x)schema.output_index.(x),g{2});
 add_block('simulink/Signal Routing/Selector',[sub '/Select_Actual_Outputs'], ...
    'NumberOfDimensions','1','IndexOptionArray',{'Index vector (dialog)'}, ...
    'Indices',mat2str(idx),'InputPortWidth','48','Position',[150 110 250 180]);
 add_block('simulink/Sinks/Scope',[sub '/Scope'],'Position',[380 120 430 165]);
 wire(sub,'In1/1','Select_Actual_Outputs/1','');wire(sub,'Select_Actual_Outputs/1','Scope/1','');
 note(sub,strjoin(g{2},' / '),[90 40],12);
 wire(b,'AeroController_CPP/1',[g{1} '/1'],'');
end
note(b,'실제 C++ 계산 + 내부 상태 유지',[30 30],21);
note(b,'계산 블록 더블클릭: 실제 소스 열기 / 아래 블록: 계산된 중간값 Scope',[30 75],12);
% Reduced plant (explicitly not PX4).
add_block('simulink/User-Defined Functions/S-Function',[c '/T022_Reduced_Plant'], ...
    'FunctionName','px4_reduced_plant','Parameters','PV_config, PV_plant','Position',[180 115 455 285], ...
    'FontName','Malgun Gothic','FontSize','13','OpenFcn', ...
    'edit(fullfile(fileparts(get_param(bdroot,''FileName'')),''simulink_src'',''executable'',''reduced_plant.hpp''));');
add_block('simulink/Sources/Constant',[c '/Vertical_Disturbance'],'Value','0','Position',[55 305 100 335]);
set_param([c '/In1'],'Position',[30 150 60 170]);set_param([c '/Out1'],'Position',[560 190 590 210]);
wire(c,'In1/1','T022_Reduced_Plant/1','q_d / thrust / valid');
wire(c,'Vertical_Disturbance/1','T022_Reduced_Plant/2','up acceleration [m/s^2]');
wire(c,'T022_Reduced_Plant/1','Out1/1','22-state feedback');
note(c,'실행 가능한 간략 동역학',[50 30],21);
note(c,'자세 1차 지연 → 모터 1차 지연 → 공력/CT(J) → 속도·위치 적분',[50 70],12);
note(c,'PX4 자세/각속도 제어·제어 배분·EKF·DDS·Hold 동역학은 포함하지 않습니다.',[50 390],12);
note(c,'모터 피드백은 동일 출력의 시험용 값입니다. 모터 포화/자세 여유 판정에는 SITL 로그를 사용하세요.',[50 425],12);
% Real logs and real stop condition.
set_param([e '/In1'],'Position',[30 190 60 210]);
add_block('simulink/Signal Routing/From',[e '/ControllerTrace'],'GotoTag','PV_ControllerTrace','Position',[30 290 130 310]);
add_block('simulink/Signal Routing/From',[e '/LocalStage'],'GotoTag','PV_LocalStage','Position',[30 390 130 410]);
resultSources={'In1','ControllerTrace','LocalStage'};
for k=1:3
 vars={'sim_state','sim_control','sim_supervisor'};
 add_block('simulink/Sinks/To Workspace',[e '/' vars{k}],'VariableName',vars{k},'SaveFormat','Timeseries', ...
  'Position',[180 90+100*k 330 120+100*k]);
 wire(e,[resultSources{k} '/1'],[vars{k} '/1'],'');
end
add_block('simulink/Sinks/Scope',[e '/Flight_States'],'Position',[425 180 470 230]);wire(e,'In1/1','Flight_States/1','');
add_block('simulink/Signal Routing/Selector',[e '/Stop_Fields'],'NumberOfDimensions','1', ...
    'IndexOptionArray',{'Index vector (dialog)'},'Indices',mat2str([schema.output_index.valid schema.output_index.handover_ready]), ...
    'InputPortWidth','48','Position',[435 300 490 370]);wire(e,'ControllerTrace/1','Stop_Fields/1','');
add_block('simulink/User-Defined Functions/Fcn',[e '/Finished_or_Invalid'],'Expr','(u[1]<0.5)||(u[2]>0.5)','Position',[550 315 720 355]);
add_block('simulink/Sinks/Stop Simulation',[e '/Stop'],'Position',[790 320 830 350]);
wire(e,'Stop_Fields/1','Finished_or_Invalid/1','');wire(e,'Finished_or_Invalid/1','Stop/1','');
note(e,'계산 결과 / 종료 판정',[30 35],21);
note(e,'신호 설명은 CURRENT_SIMULINK_EXECUTABLE.md 참고',[30 85],12);
% Root topology only after all subsystem ports exist.
wire(mdl,'Targets/1','Current_CPP_Controller/2','목표');
wire(mdl,'Current_CPP_Controller/1','Reduced_Dynamics/1','계산 출력');
wire(mdl,'Reduced_Dynamics/1','Results/1','');
h=wire(mdl,'Reduced_Dynamics/1','Current_CPP_Controller/1','');
pa=get_param(get_param([mdl '/Reduced_Dynamics'],'PortHandles').Outport,'Position');
pb=get_param(get_param([mdl '/Current_CPP_Controller'],'PortHandles').Inport(1),'Position');
set_param(h,'Points',[pa;pa(1)+30 pa(2);pa(1)+30 425;pb(1)-40 425;pb(1)-40 pb(2);pb]);
note(mdl,'실행 가능한 현재 C++ 제어기',[55 30],24);
note(mdl,'Run: 가속 → 감속 → 인계 준비까지 계산 / 각 블록 더블클릭: 내부 실행 블록',[55 85],13);
note(mdl,'상태 피드백',[480 445],13);
note(mdl,sprintf('추력 %.0f%% · 공력 보조 %.0f%% · %.1f km 계획 감속 / %.1f km 경계', ...
 100*schema.config_values(strcmp(schema.config_names,'target_collective')), ...
 100*schema.config_values(strcmp(schema.config_names,'aero_perpendicular_force_scale')), ...
 schema.config_values(strcmp(schema.config_names,'planned_brake_distance_m'))/1000, ...
 schema.config_values(strcmp(schema.config_names,'forward_distance_limit_m'))/1000),[55 495],13);
note(mdl,'제어기: 실제 C++ 소스 / 동역학: 간략 시험 모델 / 실제 PX4 Hold 확인은 기존 SITL 사용',[55 535],12);
set_param(mdl,'Location',[35 70 1510 820],'ZoomFactor','FitSystem');
for parent={a,b,c,e},set_param(parent{1},'ZoomFactor','FitSystem');end
save_system(mdl,fullfile(root,[mdl '.slx']));
set_param(mdl,'SimulationCommand','update');
print(['-s' mdl],'-dpng','-r130',fullfile(root,'verification','simulink','executable_overview.png'));
print(['-s' b],'-dpng','-r130',fullfile(root,'verification','simulink','executable_controller.png'));
save_system(mdl);
fprintf('EXECUTABLE_MODEL_CREATED=%s\n',fullfile(root,[mdl '.slx']));
end
function p=box(parent,name,pos,ni,no,label,color)
p=[parent '/' name];add_block('built-in/SubSystem',p,'Position',pos,'BackgroundColor',color, ...
 'FontName','Malgun Gothic','FontSize','14','ShowName','off');
for k=1:ni,add_block('simulink/Ports & Subsystems/In1',[p '/In' num2str(k)],'Port',num2str(k),'Position',[25 80*k 55 20+80*k],'ShowName','off');end
for k=1:no,add_block('simulink/Ports & Subsystems/Out1',[p '/Out' num2str(k)],'Port',num2str(k),'Position',[560 80*k 590 20+80*k],'ShowName','off');end
set_param(p,'MaskDisplay',['disp(''' strrep(label,newline,'\n') ''')'],'MaskIconOpaque','opaque','MaskIconFrame','on','OpenFcn','open_system(gcb,''force'')');
end
function h=wire(p,a,b,label)
h=add_line(p,a,b,'autorouting','on');set_param(h,'Name',label,'FontName','Malgun Gothic','FontSize','11');
end
function note(p,t,pos,sz)
a=Simulink.Annotation(p,t);a.Position=pos;a.FontName='Malgun Gothic';a.FontSize=sz;
end
