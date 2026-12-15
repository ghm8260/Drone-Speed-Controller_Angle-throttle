function verify_current_control
src=fileparts(mfilename('fullpath'));root=fileparts(fileparts(src));addpath(src);
schema=px4_current_setup('');
folder=fullfile(root,'verification','simulink','current_executable');
input=readmatrix(fullfile(folder,'replay_inputs.csv'));expected=readmatrix(fullfile(folder,'replay_expected.csv'));
assignin('base','PV_replay_state',[input(:,1) input(:,2:23)]);
assignin('base','PV_replay_request',[input(:,1) input(:,24:28)]);
assignin('base','PV_replay_events',[input(:,1) input(:,29:32)]);
mdl='PX4_Current_Replay_Test';
if bdIsLoaded(mdl),close_system(mdl,0);end
new_system(mdl);
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','PV_dt', ...
 'StopTime',sprintf('%.17g',input(end,1)),'ReturnWorkspaceOutputs','on','SaveOutput','off');
names={'state','request','events'};
for k=1:3
 add_block('simulink/Sources/From Workspace',[mdl '/' names{k}], ...
 'VariableName',['PV_replay_' names{k}],'Interpolate','off','SampleTime','PV_dt', ...
 'OutputAfterFinalValue','Holding final value','Position',[40 70*k 170 70*k+40]);
end
add_block('simulink/User-Defined Functions/S-Function',[mdl '/Actual_CPP'], ...
 'FunctionName','px4_current_core','Parameters','PV_config','Position',[280 80 470 260]);
for k=1:3,add_line(mdl,[names{k} '/1'],sprintf('Actual_CPP/%d',k));end
add_block('simulink/Sinks/To Workspace',[mdl '/Output'],'VariableName','replay_out','SaveFormat','Timeseries','Position',[560 110 700 150]);
add_block('simulink/Sinks/Terminator',[mdl '/Stage'],'Position',[570 230 590 250]);
add_line(mdl,'Actual_CPP/1','Output/1');add_line(mdl,'Actual_CPP/2','Stage/1');
fprintf('REPLAY_STARTED samples=%d\n',height(input));
result=sim(mdl);actual=result.replay_out.Data;
assert(isequal(size(actual),size(expected)),'Replay dimensions mismatch');
assert(isequal(isnan(actual),isnan(expected)),'NaN validity mask mismatch');
assert(isequal(isinf(actual),isinf(expected)),'Inf validity mask mismatch');
difference=abs(actual-expected);difference(~isfinite(difference))=0;
tolerance=1e-8+1e-9*abs(expected);tolerance(isnan(expected))=0;
pass=all(difference<=tolerance,'all');
[maxerr,idx]=max(difference,[],'all','linear');[row,col]=ind2sub(size(difference),idx);
report=struct('samples',size(actual,1),'outputs_per_sample',size(actual,2), ...
 'max_absolute_error',maxerr,'max_error_row',row,'max_error_signal',schema.output_names{col}, ...
 'absolute_tolerance',1e-8,'relative_tolerance',1e-9,'nan_masks_match',true,'all_outputs_pass',pass, ...
 'comparison','WSL g++ direct original AeroController vs Windows C++ Simulink S-function; same input samples', ...
 'source_hashes',schema.source_hashes);
writematrix(actual,fullfile(folder,'simulink_actual.csv'));
writematrix(max(difference,[],1),fullfile(folder,'max_error_per_signal.csv'));
fid=fopen(fullfile(folder,'replay_comparison.json'),'w');fprintf(fid,'%s\n',jsonencode(report,'PrettyPrint',true));fclose(fid);
fprintf('REPLAY_MAX_ERROR=%.17g signal=%s row=%d pass=%d\n',maxerr,schema.output_names{col},row,pass);
assert(pass,'Native C++/Simulink numerical mismatch');
% Repeated model initialization must reset all PWork, observer and integral state.
again=sim(mdl);
assert(isequaln(actual,again.replay_out.Data),'Second run state was not reset');
report.repeated_run_identical=true;
fid=fopen(fullfile(folder,'replay_comparison.json'),'w');fprintf(fid,'%s\n',jsonencode(report,'PrettyPrint',true));fclose(fid);
close_system(mdl,0);
fprintf('REPLAY_REPEAT_PASS\n');
% Run the saved user-facing model from a clean load.
closed='PX4_Current_Control';
if bdIsLoaded(closed),close_system(closed,0);end
load_system(fullfile(root,[closed '.slx']));
assignin('base','PV_plant',[60 0 .25]);
r=sim(closed);
s=r.sim_state.Data;o=r.sim_control.Data;t=r.sim_state.Time;
valid=schema.output_index.valid;ready=schema.output_index.handover_ready;
assert(all(o(:,valid)==1),'Closed loop controller became invalid');
assert(o(end,ready)==1,'Reduced plant did not reach handover-ready');
v=hypot(s(:,10),s(:,11))*3.6;h=s(:,3)-s(1,3);
first=find(r.sim_supervisor.Data==2,1);
closedreport=struct('plant','reduced order: not PX4/Gazebo','handover_ready',true, ...
 'actual_PX4_Hold_verified',false,'duration_s',t(end),'max_speed_kmh',max(v), ...
 'max_abs_height_error_m',max(abs(h)),'braking_start_m',s(first,13), ...
 'max_forward_m',max(s(:,13)),'final_speed_mps',v(end)/3.6,'final_height_error_m',h(end), ...
 'motor_allocation_tested',false);
fid=fopen(fullfile(folder,'closed_loop.json'),'w');fprintf(fid,'%s\n',jsonencode(closedreport,'PrettyPrint',true));fclose(fid);
writematrix([t s o],fullfile(folder,'closed_loop.csv'));
f=figure('Visible','off','Color','white','Position',[100 100 1100 750]);
subplot(3,2,1);plot(t,v);ylabel('Speed [km/h]');grid on;
subplot(3,2,2);plot(t,h);ylabel('Height error [m]');grid on;
subplot(3,2,3);plot(t,-100*o(:,7));ylabel('Collective [%]');grid on;
subplot(3,2,4);plot(t,s(:,13));ylabel('Forward distance [m]');yline(1700,'--');yline(2000,'--');grid on;
subplot(3,2,5);plot(t,o(:,schema.output_index.vertical_disturbance_mps2));ylabel('Vertical DOB [m/s^2]');xlabel('Time [s]');grid on;
subplot(3,2,6);plot(t,o(:,9));ylabel('Controller phase');xlabel('Time [s]');grid on;
sgtitle('Current C++ controller + reduced-order test plant (not PX4/Gazebo)');
exportgraphics(f,fullfile(folder,'closed_loop.png'),'Resolution',150);close(f);
fprintf('CLOSED_LOOP_PASS speed=%.6f km/h height=%.6f m stop=%.6f m\n',max(v),max(abs(h)),max(s(:,13)));
% Nonzero start height/yaw: reset capture and independent instance lifecycle.
assignin('base','PV_plant',[35 .7 .25]);r2=sim(closed);
assert(r2.sim_control.Data(end,ready)==1,'Second initial condition did not finish');
assert(max(abs(r2.sim_state.Data(:,3)-35))<5,'Height reference capture failed');
report.second_closed_loop_initial_condition_pass=true;
fid=fopen(fullfile(folder,'replay_comparison.json'),'w');fprintf(fid,'%s\n',jsonencode(report,'PrettyPrint',true));fclose(fid);
assignin('base','PV_plant',[60 0 .25]);
close_system(closed,0);
fprintf('ALL_CURRENT_SIMULINK_CHECKS_PASS\n');
end
