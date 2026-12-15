function result=run_current_control
% Run the actual C++ controller against the explicitly reduced-order plant.
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));addpath(fileparts(mfilename('fullpath')));
mdl='PX4_Current_Control';
if ~exist(fullfile(root,[mdl '.slx']),'file'),build_current_control;end
load_system(fullfile(root,[mdl '.slx']));
open_system(mdl);set_param(mdl,'ZoomFactor','FitSystem');
result=sim(mdl);
schema=evalin('base','PV_schema');
s=result.sim_state.Data;o=result.sim_control.Data;t=result.sim_state.Time;
f=figure('Name','현재 C++ 제어기 / 간략 동역학','Color','white','Position',[100 100 1100 750]);
subplot(3,2,1);plot(t,hypot(s(:,10),s(:,11))*3.6);ylabel('Speed [km/h]');grid on;
subplot(3,2,2);plot(t,s(:,3)-s(1,3));ylabel('Height error [m]');grid on;
subplot(3,2,3);plot(t,-100*o(:,7));ylabel('Collective [%]');grid on;
subplot(3,2,4);plot(t,s(:,13));ylabel('Forward distance [m]');grid on;
subplot(3,2,5);plot(t,o(:,schema.output_index.vertical_disturbance_mps2));ylabel('Vertical DOB [m/s^2]');xlabel('Time [s]');grid on;
subplot(3,2,6);plot(t,o(:,9));ylabel('Controller phase');xlabel('Time [s]');grid on;
sgtitle('Current C++ controller + reduced-order test plant (not PX4/Gazebo)');
assignin('base','current_control_result',result);
fprintf('Maximum speed: %.6f km/h\n',max(hypot(s(:,10),s(:,11))*3.6));
fprintf('Maximum height error: %.6f m\n',max(abs(s(:,3)-s(1,3))));
fprintf('Final distance: %.6f m; handover-ready: %d; valid: %d\n',s(end,13),o(end,schema.output_index.handover_ready),o(end,8));
if ~o(end,8),warning('Controller fault %d; see current_control_result.sim_control.',o(end,10));end
end
