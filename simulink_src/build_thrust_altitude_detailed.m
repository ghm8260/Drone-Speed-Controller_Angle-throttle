function build_thrust_altitude_detailed
% Build an executable, inspectable graphical counterpart of the C++ controller.
% Native blocks implement control math; small embedded MATLAB Function blocks
% implement validation, phase bookkeeping and quaternion SLERP only.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
mdl='PX4_ThrustAltitude_Detailed';
if bdIsLoaded(mdl),close_system(mdl,0);end
load_system('simulink');new_system(mdl);
[ctl,cfg_vec,initial_context]=thrust_altitude_model_params;
mw=get_param(mdl,'ModelWorkspace');
assignin(mw,'ctl',ctl);assignin(mw,'cfg_vec',cfg_vec);assignin(mw,'initial_context',initial_context);
set_param(mdl,'Solver','FixedStepDiscrete','FixedStep','0.01','StartTime','0', ...
    'StopTime','44.99','SaveOutput','on','OutputSaveName','yout','SaveFormat','Dataset', ...
    'ReturnWorkspaceOutputs','on','SignalLogging','off','LoadExternalInput','on', ...
    'ExternalInput','px4_controller_inputs','SimulationMode','normal');
set_param(mdl,'InitFcn',sprintf("if ~evalin('base','exist(''px4_controller_inputs'',''var'')'), run(fullfile(fileparts(get_param(bdroot,'FileName')),'load_thrust_altitude_demo.m')); end"));

% Top-level interface. Feedback vector preserves the PX4 NED convention.
ip(mdl,'thrust_body_sp',1,3,[25 220 55 240]);
ip(mdl,'height_sp',2,1,[25 90 55 110]);
ip(mdl,'yaw_sp',3,1,[25 330 55 350]);
ip(mdl,'PX4_feedback',4,9,[25 530 55 550]);
ip(mdl,'reset',5,1,[25 730 55 750]);
ip(mdl,'initial_collective',6,1,[25 800 55 820]);
blk(mdl,'Config','simulink/Sources/Constant',[400 900 490 940],'Value','cfg_vec');
blk(mdl,'Controller_Memory','simulink/Discrete/Unit Delay',[2060 790 2190 840], ...
    'InitialCondition','initial_context','SampleTime','ctl.sample_time');
blk(mdl,'Pack_Request','simulink/Signal Routing/Mux',[165 200 170 350],'Inputs','[3 1 1]');
wire(mdl,'thrust_body_sp/1','Pack_Request/1');wire(mdl,'height_sp/1','Pack_Request/2');wire(mdl,'yaw_sp/1','Pack_Request/3');
selector(mdl,'Requested_Body_Z',[180 390 235 430],3,3);
blk(mdl,'Requested_Collective','simulink/Math Operations/Gain',[265 390 330 430],'Gain','-1');
wire(mdl,'thrust_body_sp/1','Requested_Body_Z/1');wire(mdl,'Requested_Body_Z/1','Requested_Collective/1');

feedback=[mdl '/NED_to_Height_Up']; sub(mdl,'NED_to_Height_Up',[160 510 330 625],{'px4_feedback'},9,{'state_up','height','v_up'});
selector(feedback,'Time',[140 30 190 60],9,1:2);selector(feedback,'Z_VZ',[140 100 190 140],9,3:4);
selector(feedback,'Q_Valid',[140 190 190 230],9,5:9);
blk(feedback,'Up_Positive','simulink/Math Operations/Gain',[260 100 350 140],'Gain','-1');
blk(feedback,'State_Up','simulink/Signal Routing/Mux',[460 40 465 220],'Inputs','[2 2 5]');
selector(feedback,'Height',[440 280 490 310],2,1);selector(feedback,'Vertical_Speed',[440 350 490 380],2,2);
for name={'Time','Z_VZ','Q_Valid'},wire(feedback,'px4_feedback/1',[name{1} '/1']);end
wire(feedback,'Z_VZ/1','Up_Positive/1');wire(feedback,'Time/1','State_Up/1');wire(feedback,'Up_Positive/1','State_Up/2');wire(feedback,'Q_Valid/1','State_Up/3');
wire(feedback,'Up_Positive/1','Height/1');wire(feedback,'Up_Positive/1','Vertical_Speed/1');
wire(feedback,'State_Up/1','state_up/1');wire(feedback,'Height/1','height/1');wire(feedback,'Vertical_Speed/1','v_up/1');
note(feedback,'h = -z_NED; v_up = -vz_NED. q remains body FRD -> NED.',[140 420]);

guard=[mdl '/Input_Check_and_Entry'];sub(mdl,'Input_Check_and_Entry',[410 500 630 725], ...
    {'state','request','reset','initial_u','previous','config'},[9 5 1 1 19 26],{'context','valid','dt','q_actual','cos_actual'});
kernel(guard,'Checks_and_Reset',[230 40 600 420],fullfile(root,'simulink_src','input_guard.m'));
connectKernel(guard,'Checks_and_Reset',{'state','request','reset','initial_u','previous','config'}, ...
    {'context','valid','dt','q_actual','cos_actual'});
note(guard,'C++: reset(), configValid(), stateValid(), requestValid(), step() entry. Fault is latched.',[220 470]);

hp=[mdl '/Height_P'];sub(mdl,'Height_P',[410 70 590 200],{'h_sp','h_fb'},[1 1],{'v_up_sp','h_error'});
blk(hp,'Height_Error','simulink/Math Operations/Sum',[160 80 190 140],'Inputs','+-');
blk(hp,'Height_P_Gain','simulink/Math Operations/Gain',[260 85 340 135],'Gain','ctl.height_p');
blk(hp,'Vertical_Speed_Limit','simulink/Discontinuities/Saturation',[420 85 530 135], ...
    'UpperLimit','ctl.vertical_speed_limit_mps','LowerLimit','-ctl.vertical_speed_limit_mps');
wire(hp,'h_sp/1','Height_Error/1');wire(hp,'h_fb/1','Height_Error/2');wire(hp,'Height_Error/1','Height_P_Gain/1');
wire(hp,'Height_P_Gain/1','Vertical_Speed_Limit/1');wire(hp,'Vertical_Speed_Limit/1','v_up_sp/1');wire(hp,'Height_Error/1','h_error/1');
note(hp,'v_up_sp = clamp(height_p * (h_sp - h), +/- vertical_speed_limit).',[160 220]);

vp=[mdl '/Vertical_Speed_PI'];sub(mdl,'Vertical_Speed_PI',[690 60 900 215],{'v_sp','v_fb','context'},[1 1 19],{'a_up_sp','raw_acc','v_error'});
blk(vp,'Velocity_Error','simulink/Math Operations/Sum',[160 60 190 120],'Inputs','+-');
blk(vp,'Vertical_P','simulink/Math Operations/Gain',[255 65 340 115],'Gain','ctl.vertical_speed_p');
selector(vp,'Previous_Integral',[180 230 280 270],19,7);
blk(vp,'P_plus_I','simulink/Math Operations/Sum',[420 75 450 150],'Inputs','++');
blk(vp,'Acceleration_Limit','simulink/Discontinuities/Saturation',[540 80 650 130], ...
    'UpperLimit','ctl.acceleration_limit_mps2','LowerLimit','-ctl.acceleration_limit_mps2');
wire(vp,'v_sp/1','Velocity_Error/1');wire(vp,'v_fb/1','Velocity_Error/2');wire(vp,'Velocity_Error/1','Vertical_P/1');
wire(vp,'context/1','Previous_Integral/1');wire(vp,'Vertical_P/1','P_plus_I/1');wire(vp,'Previous_Integral/1','P_plus_I/2');
wire(vp,'P_plus_I/1','Acceleration_Limit/1');wire(vp,'Acceleration_Limit/1','a_up_sp/1');wire(vp,'P_plus_I/1','raw_acc/1');wire(vp,'Velocity_Error/1','v_error/1');
note(vp,'Integral update is visible in Conditional_Integrator; memory is one sample delayed.',[160 350]);

force=[mdl '/Vertical_Force_to_Pitch'];sub(mdl,'Vertical_Force_to_Pitch',[980 40 1210 240], ...
    {'a_up_sp','u_requested'},[1 1],{'u_vertical','pitch_goal','ratio','bounded_ratio','angle_limited'});
blk(force,'a_over_g','simulink/Math Operations/Gain',[150 30 230 70],'Gain','1/ctl.gravity');
blk(force,'One','simulink/Sources/Constant',[160 115 205 145],'Value','1');
blk(force,'Gravity_Plus_Acceleration','simulink/Math Operations/Sum',[280 40 310 120],'Inputs','++');
blk(force,'Hover_Thrust_Scale','simulink/Math Operations/Gain',[370 55 475 105],'Gain','ctl.hover_thrust');
blk(force,'Vertical_Fraction','simulink/Math Operations/Divide',[540 70 595 140]);
blk(force,'Cosine_Feasible_Range','simulink/Discontinuities/Saturation',[650 80 770 130], ...
    'UpperLimit','1','LowerLimit','cos(ctl.tilt_max_rad)');
blk(force,'Tilt_Acos','simulink/Math Operations/Trigonometric Function',[820 80 880 130],'Operator','acos');
blk(force,'Forward_Pitch_Negative','simulink/Math Operations/Gain',[920 80 990 130],'Gain','-1');
blk(force,'Clipping_Error','simulink/Math Operations/Sum',[650 230 680 300],'Inputs','+-');
blk(force,'Abs_Clipping','simulink/Math Operations/Abs',[730 245 775 285]);
blk(force,'Angle_Limited','simulink/Logic and Bit Operations/Compare To Constant',[825 245 925 285],'relop','>','const','1e-8');
wire(force,'a_up_sp/1','a_over_g/1');wire(force,'a_over_g/1','Gravity_Plus_Acceleration/1');wire(force,'One/1','Gravity_Plus_Acceleration/2');
wire(force,'Gravity_Plus_Acceleration/1','Hover_Thrust_Scale/1');wire(force,'Hover_Thrust_Scale/1','Vertical_Fraction/1');wire(force,'u_requested/1','Vertical_Fraction/2');
wire(force,'Vertical_Fraction/1','Cosine_Feasible_Range/1');wire(force,'Cosine_Feasible_Range/1','Tilt_Acos/1');wire(force,'Tilt_Acos/1','Forward_Pitch_Negative/1');
wire(force,'Vertical_Fraction/1','Clipping_Error/1');wire(force,'Cosine_Feasible_Range/1','Clipping_Error/2');wire(force,'Clipping_Error/1','Abs_Clipping/1');wire(force,'Abs_Clipping/1','Angle_Limited/1');
wire(force,'Hover_Thrust_Scale/1','u_vertical/1');wire(force,'Forward_Pitch_Negative/1','pitch_goal/1');wire(force,'Vertical_Fraction/1','ratio/1');wire(force,'Cosine_Feasible_Range/1','bounded_ratio/1');wire(force,'Angle_Limited/1','angle_limited/1');
note(force,'u_vertical = u_hover*(1+a_up/g); pitch = -acos(u_vertical/u_requested), with tilt limits.',[150 390]);

qg=[mdl '/Quaternion_Goal'];sub(mdl,'Quaternion_Goal',[1290 80 1470 210],{'pitch','yaw'},[1 1],{'q_goal'});
for k=1:2
    if k==1,n='Pitch';inp='pitch';else,n='Yaw';inp='yaw';end
    y=50+(k-1)*160;
    blk(qg,[n '_Half'],'simulink/Math Operations/Gain',[150 y 210 y+40],'Gain','0.5');
    blk(qg,[n '_Cos'],'simulink/Math Operations/Trigonometric Function',[280 y-20 340 y+20],'Operator','cos');
    blk(qg,[n '_Sin'],'simulink/Math Operations/Trigonometric Function',[280 y+60 340 y+100],'Operator','sin');
    wire(qg,[inp '/1'],[n '_Half/1']);wire(qg,[n '_Half/1'],[n '_Cos/1']);wire(qg,[n '_Half/1'],[n '_Sin/1']);
end
pairs={'Pitch_Cos','Yaw_Cos';'Pitch_Sin','Yaw_Sin';'Pitch_Sin','Yaw_Cos';'Pitch_Cos','Yaw_Sin'};
blk(qg,'Q_wxyz','simulink/Signal Routing/Mux',[730 50 735 340],'Inputs','4');
for k=1:4
    n=['Product_' num2str(k)];blk(qg,n,'simulink/Math Operations/Product',[440 30+80*k 480 65+80*k],'Inputs','**');
    wire(qg,[pairs{k,1} '/1'],[n '/1']);wire(qg,[pairs{k,2} '/1'],[n '/2']);
    if k==2
        blk(qg,'Negate_X','simulink/Math Operations/Gain',[560 190 620 225],'Gain','-1');wire(qg,[n '/1'],'Negate_X/1');wire(qg,'Negate_X/1',['Q_wxyz/' num2str(k)]);
    else,wire(qg,[n '/1'],['Q_wxyz/' num2str(k)]);end
end
wire(qg,'Q_wxyz/1','q_goal/1');note(qg,'q=[cp*cy; -sp*sy; sp*cy; cp*sy], roll=0, Hamilton wxyz, body FRD -> NED.',[150 430]);

comp=[mdl '/Actual_Tilt_Compensation'];sub(mdl,'Actual_Tilt_Compensation',[1070 420 1300 550],{'u_vertical','cos_actual'},[1 1],{'u_comp'});
blk(comp,'Actual_Projection_Divide','simulink/Math Operations/Divide',[260 70 400 150]);
wire(comp,'u_vertical/1','Actual_Projection_Divide/1');wire(comp,'cos_actual/1','Actual_Projection_Divide/2');wire(comp,'Actual_Projection_Divide/1','u_comp/1');
note(comp,'u_comp = u_vertical / R_actual(3,3). Uses measured attitude, including roll. Input guard bounds tilt.',[140 250]);

tr=[mdl '/Transition_and_Settle'];sub(mdl,'Transition_and_Settle',[1560 35 1810 325], ...
    {'context','q_goal','q_actual','h_error','v_up','u_comp','u_req','angle_limited','dt','config'}, ...
    [19 4 4 1 1 1 1 1 1 26],{'context_new','q_new','fraction','paused'});
kernel(tr,'Qualified_Progress',[200 20 430 240],fullfile(root,'simulink_src','transition_progress.m'));
sources={'context','q_actual','h_error','v_up','dt','config'};for k=1:numel(sources),wire(tr,[sources{k} '/1'],['Qualified_Progress/' num2str(k)]);end
% Same evaluation order as the C++ quintic: r^3 * (10 + r*(-15 + 6*r)).
blk(tr,'Six_r','simulink/Math Operations/Gain',[470 280 530 320],'Gain','6');
blk(tr,'Minus_15','simulink/Math Operations/Bias',[570 280 650 320],'Bias','-15');
blk(tr,'Times_r','simulink/Math Operations/Product',[690 280 730 325],'Inputs','**');
blk(tr,'Plus_10','simulink/Math Operations/Bias',[770 280 850 320],'Bias','10');
blk(tr,'r_squared','simulink/Math Operations/Product',[470 380 520 425],'Inputs','**');
blk(tr,'r_cubed','simulink/Math Operations/Product',[580 380 630 425],'Inputs','**');
blk(tr,'Smoothstep','simulink/Math Operations/Product',[900 320 950 365],'Inputs','**');
wire(tr,'Qualified_Progress/2','Six_r/1');wire(tr,'Six_r/1','Minus_15/1');wire(tr,'Minus_15/1','Times_r/1');wire(tr,'Qualified_Progress/2','Times_r/2');wire(tr,'Times_r/1','Plus_10/1');
wire(tr,'Qualified_Progress/2','r_squared/1');wire(tr,'Qualified_Progress/2','r_squared/2');wire(tr,'r_squared/1','r_cubed/1');wire(tr,'Qualified_Progress/2','r_cubed/2');wire(tr,'r_cubed/1','Smoothstep/1');wire(tr,'Plus_10/1','Smoothstep/2');
kernel(tr,'Quaternion_SLERP_and_Slew',[490 20 770 220],fullfile(root,'simulink_src','attitude_transition.m'));
wire(tr,'Qualified_Progress/1','Quaternion_SLERP_and_Slew/1');wire(tr,'q_goal/1','Quaternion_SLERP_and_Slew/2');wire(tr,'Smoothstep/1','Quaternion_SLERP_and_Slew/3');wire(tr,'dt/1','Quaternion_SLERP_and_Slew/4');wire(tr,'config/1','Quaternion_SLERP_and_Slew/5');
kernel(tr,'Stable_Dwell_and_Hold',[1060 50 1370 430],fullfile(root,'simulink_src','settle_gate.m'));
wire(tr,'Qualified_Progress/1','Stable_Dwell_and_Hold/1');
sources={'q_goal','q_actual','h_error','v_up','u_comp','u_req','angle_limited'};
for k=1:numel(sources),wire(tr,[sources{k} '/1'],['Stable_Dwell_and_Hold/' num2str(k+1)]);end
wire(tr,'Qualified_Progress/2','Stable_Dwell_and_Hold/9');wire(tr,'Qualified_Progress/3','Stable_Dwell_and_Hold/10');wire(tr,'dt/1','Stable_Dwell_and_Hold/11');wire(tr,'config/1','Stable_Dwell_and_Hold/12');
wire(tr,'Stable_Dwell_and_Hold/1','context_new/1');wire(tr,'Quaternion_SLERP_and_Slew/1','q_new/1');wire(tr,'Qualified_Progress/2','fraction/1');wire(tr,'Stable_Dwell_and_Hold/2','paused/1');
note(tr,'Phase 1 Transition -> 2 Settling -> 3 Holding. Time alone NEVER releases fixed collective.',[220 740]);

th=[mdl '/Collective_Select_and_Slew'];sub(mdl,'Collective_Select_and_Slew',[1910 60 2150 245], ...
    {'context','dt','u_req','u_comp'},[19 1 1 1],{'u_command','u_limited','phase'});
selector(th,'Previous_U',[150 30 240 70],19,5);selector(th,'Phase',[150 145 240 185],19,8);
blk(th,'Is_Holding','simulink/Logic and Bit Operations/Compare To Constant',[300 145 390 185],'relop','==','const','3');
blk(th,'Compensated_or_Fixed','simulink/Signal Routing/Switch',[450 100 520 200],'Criteria','u2 ~= 0');
blk(th,'Collective_Limit','simulink/Discontinuities/Saturation',[590 130 700 180],'UpperLimit','ctl.thrust_max','LowerLimit','ctl.thrust_min');
blk(th,'Requested_Delta','simulink/Math Operations/Sum',[770 120 805 190],'Inputs','+-');
blk(th,'Max_Step','simulink/Math Operations/Gain',[460 290 560 330],'Gain','ctl.thrust_slew_per_s');
blk(th,'Negative_Step','simulink/Math Operations/Gain',[620 300 690 340],'Gain','-1');
blk(th,'Limit_Up','simulink/Math Operations/MinMax',[870 150 930 210],'Function','min','Inputs','2');
blk(th,'Limit_Down','simulink/Math Operations/MinMax',[990 180 1050 240],'Function','max','Inputs','2');
blk(th,'Next_U','simulink/Math Operations/Sum',[1110 110 1145 180],'Inputs','++');
blk(th,'Limit_Error','simulink/Math Operations/Sum',[900 400 930 460],'Inputs','+-');
blk(th,'Abs_Error','simulink/Math Operations/Abs',[985 410 1035 450]);
blk(th,'U_Limited','simulink/Logic and Bit Operations/Compare To Constant',[1100 410 1200 450],'relop','>','const','1e-8');
wire(th,'context/1','Previous_U/1');wire(th,'context/1','Phase/1');wire(th,'Phase/1','Is_Holding/1');wire(th,'Is_Holding/1','Compensated_or_Fixed/2');wire(th,'u_req/1','Compensated_or_Fixed/1');wire(th,'u_comp/1','Compensated_or_Fixed/3');
wire(th,'Compensated_or_Fixed/1','Collective_Limit/1');wire(th,'Collective_Limit/1','Requested_Delta/1');wire(th,'Previous_U/1','Requested_Delta/2');wire(th,'dt/1','Max_Step/1');wire(th,'Max_Step/1','Negative_Step/1');
wire(th,'Requested_Delta/1','Limit_Up/1');wire(th,'Max_Step/1','Limit_Up/2');wire(th,'Limit_Up/1','Limit_Down/1');wire(th,'Negative_Step/1','Limit_Down/2');wire(th,'Previous_U/1','Next_U/1');wire(th,'Limit_Down/1','Next_U/2');
wire(th,'Compensated_or_Fixed/1','Limit_Error/1');wire(th,'Next_U/1','Limit_Error/2');wire(th,'Limit_Error/1','Abs_Error/1');wire(th,'Abs_Error/1','U_Limited/1');wire(th,'Next_U/1','u_command/1');wire(th,'U_Limited/1','u_limited/1');wire(th,'Phase/1','phase/1');
note(th,'During Transition/Settling: actual-attitude compensation. Holding: user collective. Both are slew-limited.',[160 550]);

aw=[mdl '/Conditional_Integrator'];sub(mdl,'Conditional_Integrator',[1460 500 1800 790], ...
    {'context','v_error','raw_acc','a_sp','ratio','bounded_ratio','u_vertical','cos_actual','u_command','phase','u_limited','dt'}, ...
    [19 1 1 1 1 1 1 1 1 1 1 1],{'I_next'});
selector(aw,'Previous_I',[160 25 250 65],19,7);
blk(aw,'Produced_Vertical','simulink/Math Operations/Product',[160 460 220 510],'Inputs','**');
wire(aw,'u_command/1','Produced_Vertical/1');wire(aw,'cos_actual/1','Produced_Vertical/2');
lhs={'raw_acc','ratio','u_vertical'};rhs={'a_sp','bounded_ratio','Produced_Vertical'};
for k=1:3
    y=100+(k-1)*170;n=num2str(k);
    blk(aw,['Limit_Residual_' n],'simulink/Math Operations/Sum',[300 y 330 y+70],'Inputs','+-');
    blk(aw,['Push_Direction_' n],'simulink/Math Operations/Product',[420 y+10 470 y+60],'Inputs','**');
    blk(aw,['Pushing_' n],'simulink/Logic and Bit Operations/Compare To Zero',[550 y+10 640 y+60],'relop','>');
    wire(aw,[lhs{k} '/1'],['Limit_Residual_' n '/1']);wire(aw,[rhs{k} '/1'],['Limit_Residual_' n '/2']);
    wire(aw,['Limit_Residual_' n '/1'],['Push_Direction_' n '/1']);wire(aw,'v_error/1',['Push_Direction_' n '/2']);wire(aw,['Push_Direction_' n '/1'],['Pushing_' n '/1']);
end
blk(aw,'Not_Holding','simulink/Logic and Bit Operations/Compare To Constant',[560 640 660 680],'relop','~=','const','3');
blk(aw,'Pushing_Thrust_Limit','simulink/Logic and Bit Operations/Logical Operator',[720 430 800 530],'Operator','AND','Inputs','3');
blk(aw,'Any_Limit','simulink/Logic and Bit Operations/Logical Operator',[870 200 940 300],'Operator','OR','Inputs','3');
blk(aw,'Integrate_Enable','simulink/Logic and Bit Operations/Logical Operator',[1000 225 1070 275],'Operator','NOT');
wire(aw,'phase/1','Not_Holding/1');wire(aw,'Pushing_3/1','Pushing_Thrust_Limit/1');wire(aw,'Not_Holding/1','Pushing_Thrust_Limit/2');wire(aw,'u_limited/1','Pushing_Thrust_Limit/3');
wire(aw,'Pushing_1/1','Any_Limit/1');wire(aw,'Pushing_2/1','Any_Limit/2');wire(aw,'Pushing_Thrust_Limit/1','Any_Limit/3');wire(aw,'Any_Limit/1','Integrate_Enable/1');
wire(aw,'context/1','Previous_I/1');
blk(aw,'Ki','simulink/Math Operations/Gain',[770 30 850 70],'Gain','ctl.vertical_speed_i');
blk(aw,'Delta_I','simulink/Math Operations/Product',[910 35 960 95],'Inputs','**');
blk(aw,'Integrate','simulink/Math Operations/Sum',[1020 30 1050 100],'Inputs','++');
blk(aw,'Integral_Limit','simulink/Discontinuities/Saturation',[1110 35 1210 85],'UpperLimit','ctl.integral_limit_mps2','LowerLimit','-ctl.integral_limit_mps2');
blk(aw,'Freeze_or_Update','simulink/Signal Routing/Switch',[1290 100 1360 200],'Criteria','u2 ~= 0');
wire(aw,'v_error/1','Ki/1');wire(aw,'Ki/1','Delta_I/1');wire(aw,'dt/1','Delta_I/2');wire(aw,'Previous_I/1','Integrate/1');wire(aw,'Delta_I/1','Integrate/2');wire(aw,'Integrate/1','Integral_Limit/1');wire(aw,'Integral_Limit/1','Freeze_or_Update/1');wire(aw,'Integrate_Enable/1','Freeze_or_Update/2');wire(aw,'Previous_I/1','Freeze_or_Update/3');wire(aw,'Freeze_or_Update/1','I_next/1');
note(aw,'Freeze only when velocity error pushes further into an active limit. C++ integral update is after current outputs.',[200 810]);

out=[mdl '/Output_and_Memory'];sub(mdl,'Output_and_Memory',[2270 55 2520 390], ...
    {'guard_context','context','valid','q_new','u_new','I_new','v_sp','a_sp','u_vertical','u_comp','fraction','limited','paused'}, ...
    [19 19 1 4 1 1 1 1 1 1 1 1 1],{'q_d','thrust_body','valid_out','phase_error','diagnostics','memory'});
kernel(out,'Pack_and_Invalid_Gate',[280 30 700 620],fullfile(root,'simulink_src','output_and_memory.m'));
connectKernel(out,'Pack_and_Invalid_Gate',{'guard_context','context','valid','q_new','u_new','I_new','v_sp','a_sp','u_vertical','u_comp','fraction','limited','paused'}, ...
    {'q_d','thrust_body','valid_out','phase_error','diagnostics','memory'});
note(out,'valid=false -> q_d/thrust_body are NaN: do not transmit. phase/error remain visible. No ROS 2 publishing in this model.',[250 840]);
blk(mdl,'Any_Limited','simulink/Logic and Bit Operations/Logical Operator',[2040 450 2130 510],'Operator','OR','Inputs','2');

% All inter-subsystem connections are real visible lines (no Goto/From).
connections={
 'PX4_feedback/1','NED_to_Height_Up/1'; 'NED_to_Height_Up/1','Input_Check_and_Entry/1';
 'Pack_Request/1','Input_Check_and_Entry/2';'reset/1','Input_Check_and_Entry/3';'initial_collective/1','Input_Check_and_Entry/4';
 'Controller_Memory/1','Input_Check_and_Entry/5';'Config/1','Input_Check_and_Entry/6';
 'height_sp/1','Height_P/1';'NED_to_Height_Up/2','Height_P/2';
 'Height_P/1','Vertical_Speed_PI/1';'NED_to_Height_Up/3','Vertical_Speed_PI/2';'Input_Check_and_Entry/1','Vertical_Speed_PI/3';
 'Vertical_Speed_PI/1','Vertical_Force_to_Pitch/1';'Requested_Collective/1','Vertical_Force_to_Pitch/2';
 'Vertical_Force_to_Pitch/2','Quaternion_Goal/1';'yaw_sp/1','Quaternion_Goal/2';
 'Vertical_Force_to_Pitch/1','Actual_Tilt_Compensation/1';'Input_Check_and_Entry/5','Actual_Tilt_Compensation/2';
 'Input_Check_and_Entry/1','Transition_and_Settle/1';'Quaternion_Goal/1','Transition_and_Settle/2';
 'Input_Check_and_Entry/4','Transition_and_Settle/3';'Height_P/2','Transition_and_Settle/4';'NED_to_Height_Up/3','Transition_and_Settle/5';
 'Actual_Tilt_Compensation/1','Transition_and_Settle/6';'Requested_Collective/1','Transition_and_Settle/7';
 'Vertical_Force_to_Pitch/5','Transition_and_Settle/8';'Input_Check_and_Entry/3','Transition_and_Settle/9';'Config/1','Transition_and_Settle/10';
 'Transition_and_Settle/1','Collective_Select_and_Slew/1';'Input_Check_and_Entry/3','Collective_Select_and_Slew/2';'Requested_Collective/1','Collective_Select_and_Slew/3';'Actual_Tilt_Compensation/1','Collective_Select_and_Slew/4';
 'Input_Check_and_Entry/1','Conditional_Integrator/1';'Vertical_Speed_PI/3','Conditional_Integrator/2';'Vertical_Speed_PI/2','Conditional_Integrator/3';'Vertical_Speed_PI/1','Conditional_Integrator/4';
 'Vertical_Force_to_Pitch/3','Conditional_Integrator/5';'Vertical_Force_to_Pitch/4','Conditional_Integrator/6';'Vertical_Force_to_Pitch/1','Conditional_Integrator/7';
 'Input_Check_and_Entry/5','Conditional_Integrator/8';'Collective_Select_and_Slew/1','Conditional_Integrator/9';'Collective_Select_and_Slew/3','Conditional_Integrator/10';'Collective_Select_and_Slew/2','Conditional_Integrator/11';'Input_Check_and_Entry/3','Conditional_Integrator/12';
 'Vertical_Force_to_Pitch/5','Any_Limited/1';'Collective_Select_and_Slew/2','Any_Limited/2';
 'Input_Check_and_Entry/1','Output_and_Memory/1';'Transition_and_Settle/1','Output_and_Memory/2';'Input_Check_and_Entry/2','Output_and_Memory/3';
 'Transition_and_Settle/2','Output_and_Memory/4';'Collective_Select_and_Slew/1','Output_and_Memory/5';'Conditional_Integrator/1','Output_and_Memory/6';
 'Height_P/1','Output_and_Memory/7';'Vertical_Speed_PI/1','Output_and_Memory/8';'Vertical_Force_to_Pitch/1','Output_and_Memory/9';'Actual_Tilt_Compensation/1','Output_and_Memory/10';
 'Transition_and_Settle/3','Output_and_Memory/11';'Any_Limited/1','Output_and_Memory/12';'Transition_and_Settle/4','Output_and_Memory/13';'Output_and_Memory/6','Controller_Memory/1'};
for k=1:size(connections,1),wire(mdl,connections{k,1},connections{k,2});end
outs={'q_d','thrust_body','valid','phase_error','diagnostics'};
for k=1:numel(outs)
    op(mdl,outs{k},k,[2640 65+75*k 2670 85+75*k]);wire(mdl,['Output_and_Memory/' num2str(k)],[outs{k} '/1']);
    handles=get_param([mdl '/' outs{k}],'LineHandles');set_param(handles.Inport,'Name',outs{k});
end
note(mdl,sprintf('CUSTOM THRUST + ALTITUDE CONTROLLER | C++ graphical counterpart\nInputs: normalized body thrust + target altitude + yaw + PX4 state. Outputs: q_d + thrust_body.\nROS 2 deployment: Raspberry Pi 5 / WSL C++; PX4 keeps attitude/rate control. Hailo is outside this control loop.\nThis file replays controller inputs only. T022 physics stays in Gazebo; QGC stays on Windows.'),[400 -150]);
note(mdl,'State memory: [q_cmd(4), u, last_time, I, phase, error, entry_q(4), start, progress, settled, previous_u, previous_yaw, seen]',[650 1030]);
note(mdl,'Blue: visible control math | Orange: validation / phase / quaternion helper code | Green: output contract',[400 1120]);
set_param(guard,'BackgroundColor','[1.0,0.94,0.82]');set_param(tr,'BackgroundColor','[1.0,0.94,0.82]');set_param(out,'BackgroundColor','[0.87,0.96,0.89]');
allblocks=find_system(mdl,'Type','Block');
for k=1:numel(allblocks),try,set_param(allblocks{k},'FontSize','10');catch,end;end
save_system(mdl,fullfile(root,'simulink_src','archive',[mdl '.slx']));
load_thrust_altitude_demo;
set_param(mdl,'SimulationCommand','update');
open_system(mdl);set_param(mdl,'ZoomFactor','FitSystem');
save_system(mdl);
exportdir=fullfile(root,'verification','simulink','detailed');if ~isfolder(exportdir),mkdir(exportdir);end
print(['-s' mdl],'-dpng','-r120',fullfile(exportdir,'controller_overview.png'));
for name={'Height_P','Vertical_Speed_PI','Vertical_Force_to_Pitch','Quaternion_Goal','Actual_Tilt_Compensation','Transition_and_Settle','Collective_Select_and_Slew','Conditional_Integrator'}
    print(['-s' mdl '/' name{1}],'-dpng','-r120',fullfile(exportdir,[name{1} '.png']));
end
fprintf('MODEL_CREATED=%s\n',fullfile(root,'simulink_src','archive',[mdl '.slx']));
end

function blk(parent,name,lib,pos,varargin)
add_block(lib,[parent '/' name],'Position',pos,varargin{:});
end
function ip(parent,name,port,width,pos)
blk(parent,name,'simulink/Ports & Subsystems/In1',pos,'Port',num2str(port),'PortDimensions',num2str(width));
end
function op(parent,name,port,pos)
blk(parent,name,'simulink/Ports & Subsystems/Out1',pos,'Port',num2str(port));
end
function sub(parent,name,pos,inputs,widths,outputs)
path=[parent '/' name];blk(parent,name,'built-in/SubSystem',pos,'BackgroundColor','[0.88,0.94,1.0]');
for k=1:numel(inputs),ip(path,inputs{k},k,widths(k),[20 30+60*(k-1) 50 50+60*(k-1)]);end
for k=1:numel(outputs),op(path,outputs{k},k,[1520 30+70*(k-1) 1550 50+70*(k-1)]);end
end
function wire(parent,source,destination)
add_line(parent,source,destination,'autorouting','on');
end
function selector(parent,name,pos,width,indices)
blk(parent,name,'simulink/Signal Routing/Selector',pos,'NumberOfDimensions','1', ...
    'InputPortWidth',num2str(width),'IndexOptionArray',{'Index vector (dialog)'},'IndexParamArray',{mat2str(indices)});
end
function kernel(parent,name,pos,filename)
blk(parent,name,'simulink/User-Defined Functions/MATLAB Function',pos,'BackgroundColor','[1.0,0.94,0.82]');
rt=sfroot;chart=rt.find('-isa','Stateflow.EMChart','Path',[parent '/' name]);chart.Script=fileread(filename);
end
function connectKernel(parent,name,inputs,outputs)
for k=1:numel(inputs),wire(parent,[inputs{k} '/1'],[name '/' num2str(k)]);end
for k=1:numel(outputs),wire(parent,[name '/' num2str(k)],[outputs{k} '/1']);end
end
function note(parent,text,pos)
a=Simulink.Annotation(parent,text);a.Position=pos;a.FontSize=11;
end
