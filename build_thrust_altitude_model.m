function build_thrust_altitude_model(rebuild_detail)
% V1 reference only: excludes current ROS aerodynamic/recovery controller.
% Rebuild the legacy controller as four readable stages. The algorithm is copied,
% never reimplemented; only routing (virtual buses) and hierarchy change.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'simulink_src'));
cache=fullfile(tempdir,'Px4_velocity_simulink');
if ~isfolder(cache),mkdir(cache);end
Simulink.fileGenControl('set','CacheFolder',fullfile(cache,'cache'), ...
    'CodeGenFolder',fullfile(cache,'codegen'),'createDir',true);
if nargin<1,rebuild_detail=true;end
if rebuild_detail
    build_thrust_altitude_detailed;
else
    load_system(fullfile(root,'simulink_src','archive','PX4_ThrustAltitude_Detailed.slx'));
end
source='PX4_ThrustAltitude_Detailed';
mdl='PX4_ThrustAltitude_Offboard';
if bdIsLoaded(mdl),close_system(mdl,0);end
new_system(mdl);
set_param(mdl,'Solver','FixedStepDiscrete','FixedStep','0.01','StartTime','0', ...
    'StopTime','44.99','SaveOutput','on','OutputSaveName','yout','SaveFormat','Dataset', ...
    'ReturnWorkspaceOutputs','on','SignalLogging','off','LoadExternalInput','on', ...
    'ExternalInput','px4_controller_inputs','SimulationMode','normal');
set_param(mdl,'InitFcn',get_param(source,'InitFcn'));
[ctl,cfg_vec,initial_context]=thrust_altitude_model_params;
mw=get_param(mdl,'ModelWorkspace');
assignin(mw,'ctl',ctl);assignin(mw,'cfg_vec',cfg_vec);assignin(mw,'initial_context',initial_context);

paths=find_system(source,'SearchDepth',1,'Type','Block');
names=cellfun(@(p)get_param(p,'Name'),paths,'UniformOutput',false);
stages=containers.Map('KeyType','char','ValueType','double');
in_names={'thrust_body_sp','height_sp','yaw_sp','PX4_feedback','reset','initial_collective'};
out_names={'q_d','thrust_body','valid','phase_error','diagnostics'};
g1=[in_names {'Config','Pack_Request','Requested_Body_Z','Requested_Collective','NED_to_Height_Up','Input_Check_and_Entry'}];
g2={'Height_P','Vertical_Speed_PI'};
g3={'Vertical_Force_to_Pitch','Quaternion_Goal','Actual_Tilt_Compensation'};
for k=1:numel(names)
    n=names{k};
    if ismember(n,g1),g=1;elseif ismember(n,g2),g=2;elseif ismember(n,g3),g=3;else,g=4;end
    stages(n)=g;
end
edges=struct('src',{},'sp',{},'dst',{},'dp',{});
for k=1:numel(paths)
    ph=get_param(paths{k},'PortHandles');
    for j=1:numel(ph.Inport)
        line=get_param(ph.Inport(j),'Line');
        if line<0,continue;end
        port=get_param(line,'SrcPortHandle');
        edges(end+1)=struct('src',get_param(get_param(port,'Parent'),'Name'), ...
            'sp',get_param(port,'PortNumber'),'dst',names{k},'dp',j); %#ok<AGROW>
    end
end
% All cross-stage signals have a named bus slot. Later-stage slots are
% initialized then assigned combinationally before they are consumed.
fields={}; origins=struct('src',{},'sp',{});
for k=1:numel(edges)
    e=edges(k);
    if stages(e.src)<stages(e.dst)
        f=field(e.src,e.sp);
        if ~ismember(f,fields)
            fields{end+1}=f;origins(end+1)=struct('src',e.src,'sp',e.sp); %#ok<AGROW>
        end
    elseif stages(e.src)>stages(e.dst)
        assert(strcmp(e.src,'Controller_Memory') && strcmp(e.dst,'Input_Check_and_Entry'), ...
            'Unexpected feedback edge; review hierarchy.');
    end
end
group_names={'Input_and_State','Altitude_Control','Attitude_and_Thrust_Target','Smooth_Transition_and_Output'};
labels={sprintf('1. 입력과 상태\n목표값 / 실제 상태 확인'), ...
    sprintf('2. 고도 제어\n고도 P + 수직속도 PI'), ...
    sprintf('3. 자세·추력 목표\n피치 / 수직 추력 계산'), ...
    sprintf('4. 전환과 출력\n자세·추력 동시 전환')};
positions={[230 115 440 405],[500 195 710 325],[770 195 980 325],[1040 115 1250 405]};
colors={'[0.90 0.94 0.99]','[0.87 0.94 1.0]','[0.91 0.93 1.0]','[0.88 0.96 0.90]'};
for g=1:4
    parent=[mdl '/' group_names{g}];
    add_block('built-in/SubSystem',parent,'Position',positions{g}, ...
        'BackgroundColor',colors{g},'FontName','Malgun Gothic','FontSize','12','ShowName','off');
    set_param(parent,'MaskDisplay',['disp(''' strrep(labels{g},newline,'\n') ''')'], ...
        'MaskIconOpaque','opaque','MaskIconFrame','on','MaskIconUnits','normalized');
    set_param(parent,'OpenFcn','open_system(gcb,''force'')');
    for k=1:numel(names)
        if stages(names{k})==g,add_block(paths{k},[parent '/' names{k}]);end
    end
    needed={};
    if g>1
        for k=1:numel(edges)
            e=edges(k);
            if stages(e.dst)==g && stages(e.src)<g
                needed{end+1}=field(e.src,e.sp); %#ok<AGROW>
            end
        end
        needed=unique(needed,'stable');
        add_block('simulink/Ports & Subsystems/In1',[parent '/Control_Input'],'Port','1','Position',[20 80 50 100]);
        add_block('simulink/Signal Routing/Bus Selector',[parent '/Read_Inputs'], ...
            'OutputSignals',strjoin(needed,','),'Position',[110 60 115 60+35*numel(needed)]);
        wire(parent,'Control_Input/1','Read_Inputs/1');
    else
        add_block('simulink/Ports & Subsystems/In1',[parent '/Previous_State'], ...
            'Port','7','PortDimensions','19','Position',[20 500 50 520]);
    end
    for k=1:numel(edges)
        e=edges(k);if stages(e.dst)~=g,continue;end
        dst=sprintf('%s/%d',e.dst,e.dp);
        if strcmp(e.src,'Controller_Memory') && g==1
            src='Previous_State/1';
        elseif stages(e.src)==g
            src=sprintf('%s/%d',e.src,e.sp);
        else
            src=sprintf('Read_Inputs/%d',find(strcmp(needed,field(e.src,e.sp)),1));
        end
        wire(parent,src,dst);
    end
    if g==1
        add_block('simulink/Signal Routing/Bus Creator',[parent '/Control_Bus'], ...
            'Inputs',num2str(numel(fields)),'Position',[1600 50 1605 50+30*numel(fields)]);
        for k=1:numel(fields)
            o=origins(k);
            if stages(o.src)==1
                src=sprintf('%s/%d',o.src,o.sp);
            else
                zero=['Initial_' fields{k}];value='0';
                if strcmp(o.src,'Quaternion_Goal'),value='zeros(4,1)';end
                add_block('simulink/Sources/Constant',[parent '/' zero], ...
                    'Value',value,'Position',[1250 40+35*k 1300 60+35*k]);
                if strcmp(o.src,'Vertical_Force_to_Pitch') && o.sp==5
                    set_param([parent '/' zero],'OutDataTypeStr','boolean');
                end
                src=[zero '/1'];
            end
            h=wire(parent,src,sprintf('Control_Bus/%d',k));set_param(h,'Name',fields{k});
        end
        output(parent,'Control_Output',1);
        wire(parent,'Control_Bus/1','Control_Output/1');
    elseif g<4
        indices=find(arrayfun(@(o)stages(o.src)==g,origins));
        assigned=fields(indices);
        add_block('simulink/Signal Routing/Bus Assignment',[parent '/Update_Control_Bus'], ...
            'AssignedSignals',strjoin(assigned,','),'Position',[1200 100 1400 100+40*(numel(assigned)+1)]);
        wire(parent,'Control_Input/1','Update_Control_Bus/1');
        for j=1:numel(indices)
            o=origins(indices(j));
            wire(parent,sprintf('%s/%d',o.src,o.sp),sprintf('Update_Control_Bus/%d',j+1));
        end
        output(parent,'Control_Output',1);
        wire(parent,'Update_Control_Bus/1','Control_Output/1');
    else
        output(parent,'Previous_State',6);
        wire(parent,'Controller_Memory/1','Previous_State/1');
    end
    Simulink.BlockDiagram.arrangeSystem(parent);
    set_param(parent,'ZoomFactor','FitSystem');
end
% Root interface and order stay exactly compatible with the C++ replay tests.
for k=1:6
    add_block([source '/' in_names{k}],[mdl '/' in_names{k}]);
    ph=get_param([mdl '/' group_names{1}],'PortHandles');
    pt=get_param(ph.Inport(k),'Position');
    set_param([mdl '/' in_names{k}],'Position',[30 pt(2)-9 60 pt(2)+9], ...
        'FontName','Malgun Gothic','FontSize','11');
    wire(mdl,[in_names{k} '/1'],sprintf('%s/%d',group_names{1},k));
end
for g=1:3
    h=wire(mdl,[group_names{g} '/1'],[group_names{g+1} '/1']);
    set_param(h,'Name','');
end
for k=1:5
    add_block([source '/' out_names{k}],[mdl '/' out_names{k}]);
    ph=get_param([mdl '/' group_names{4}],'PortHandles');pt=get_param(ph.Outport(k),'Position');
    set_param([mdl '/' out_names{k}],'Position',[1370 pt(2)-9 1400 pt(2)+9], ...
        'FontName','Malgun Gothic','FontSize','11');
    wire(mdl,sprintf('%s/%d',group_names{4},k),[out_names{k} '/1']);
end
h=wire(mdl,[group_names{4} '/6'],[group_names{1} '/7']);
ph4=get_param([mdl '/' group_names{4}],'PortHandles');a=get_param(ph4.Outport(6),'Position');
ph1=get_param([mdl '/' group_names{1}],'PortHandles');b=get_param(ph1.Inport(7),'Position');
set_param(h,'Points',[a;a(1)+30 a(2);a(1)+30 470;195 470;195 b(2);b]);
set_param(h,'Name','이전 상태 / 1 sample delay');
note(mdl,'추력 지정 + 고도 유지 제어기',[230 20],20);
note(mdl,'왼쪽에서 오른쪽으로 읽으세요. 각 블록을 더블클릭하면 세부 계산이 열립니다.',[230 65],12);
note(mdl,'입력: 추력·고도·방향 + PX4 상태',[25 90],11);
note(mdl,'PX4로 전달할 계산 결과',[1270 90],11);
note(mdl,'굵은 선 = 여러 신호를 묶은 버스   |   아래 선 = 다음 계산에 사용할 이전 상태',[365 505],11);
note(mdl,'C++와 같은 계산을 표현합니다. Gazebo 물리 모델과 ROS 2 송신은 이 파일 밖에서 실행합니다.',[290 540],11);
set_param(mdl,'ZoomFactor','FitSystem');
save_system(mdl,fullfile(root,[mdl '.slx']));
load_thrust_altitude_demo;set_param(mdl,'SimulationCommand','update');
open_system(mdl);set_param(mdl,'ZoomFactor','FitSystem');save_system(mdl);
folder=fullfile(root,'verification','simulink');
print(['-s' mdl],'-dpng','-r120',fullfile(folder,'controller_overview.png'));
for g=2:3
    print(['-s' mdl '/' group_names{g}],'-dpng','-r100',fullfile(folder,[group_names{g} '.png']));
end
report=struct('main_stages',{group_names},'virtual_bus_fields',numel(fields), ...
    'root_inputs',6,'root_outputs',5,'algorithm','copied unchanged from detailed model', ...
    'source_model',fullfile(root,'simulink_src','archive',[source '.slx']));
fid=fopen(fullfile(folder,'simplification_structure.json'),'w');fprintf(fid,'%s',jsonencode(report,'PrettyPrint',true));fclose(fid);
close_system(source,0);
fprintf('SIMPLIFIED_MODEL_CREATED=%s\n',fullfile(root,[mdl '.slx']));
end

function s=field(name,port)
s=sprintf('%s_p%d',name,port);
end
function h=wire(parent,source,destination)
h=add_line(parent,source,destination,'autorouting','on');
end
function output(parent,name,number)
add_block('simulink/Ports & Subsystems/Out1',[parent '/' name], ...
    'Port',num2str(number),'Position',[1700 50+number*70 1730 70+number*70]);
end
function note(parent,text,pos,size)
a=Simulink.Annotation(parent,text);a.Position=pos;a.FontSize=size;a.FontName='Malgun Gothic';
end
