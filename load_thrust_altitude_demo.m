% Load synthetic C++ input replay. This performs no FC/network operations.
root=fileparts(mfilename('fullpath'));
data=readmatrix(fullfile(root,'verification','thrust_altitude_results','nominal_replay.csv'));
t=(0:size(data,1)-1)'*0.01;
feedback=data(:,[1 2 3 4 5 6 7 8 9]);feedback(:,3:4)=-feedback(:,3:4);
inputs={data(:,10:12),data(:,13),data(:,14),feedback,zeros(size(t)),0.5*ones(size(t))};
names={'thrust_body_sp','height_sp','yaw_sp','PX4_feedback','reset','initial_collective'};
ds=Simulink.SimulationData.Dataset;
for k=1:numel(inputs)
    ts=timeseries(inputs{k},t,'Name',names{k});ts=setinterpmethod(ts,'zoh');
    ds=ds.addElement(ts,names{k});
end
assignin('base','px4_controller_inputs',ds);
fprintf('Synthetic replay loaded: %d samples. No T022 plant or ROS transport in this model.\n',numel(t));
