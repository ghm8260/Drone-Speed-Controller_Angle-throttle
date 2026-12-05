function verify_thrust_altitude_model
% Compare the graphical Simulink implementation with real C++ output samples.
root=fileparts(mfilename('fullpath'));addpath(root);
mdl='PX4_ThrustAltitude_Offboard';load_system(fullfile(root,[mdl '.slx']));
cases={'nominal','attitude_lag','frozen_attitude','height_step','collective_decrease', ...
    'hover_model_mismatch','infeasible_tilt_limit','insufficient_collective','tilted_entry_east'};
results=struct([]);
for k=1:numel(cases)
    scenario=cases{k};
    source=fullfile(root,'verification','thrust_altitude_results',[scenario '_replay.csv']);
    ref=readmatrix(source);n=size(ref,1);t=(0:n-1)'*0.01;
    [ctl,cfg_vec,initial_context]=thrust_altitude_model_params(scenario);
    mw=get_param(mdl,'ModelWorkspace');assignin(mw,'ctl',ctl);assignin(mw,'cfg_vec',cfg_vec);assignin(mw,'initial_context',initial_context);
    feedback=ref(:,1:9);feedback(:,3:4)=-feedback(:,3:4);
    values={ref(:,10:12),ref(:,13),ref(:,14),feedback,zeros(n,1),ctl.initial_collective*ones(n,1)};
    names={'thrust_body_sp','height_sp','yaw_sp','PX4_feedback','reset','initial_collective'};
    ds=Simulink.SimulationData.Dataset;
    for j=1:numel(values)
        ts=timeseries(values{j},t,'Name',names{j});ts=setinterpmethod(ts,'zoh');
        ds=ds.addElement(ts,names{j});
    end
    assignin('base','px4_controller_inputs',ds);
    simout=sim(mdl,'StopTime',num2str(t(end),17));
    actual=[];
    assert(simout.yout.numElements==5,'Expected five root output ports.');
    for output_index=1:5
        ts=simout.yout.getElement(output_index).Values;
        if size(ts.Data,1)==n,x=reshape(ts.Data,n,[]);else,x=reshape(permute(ts.Data,[ndims(ts.Data) 1:ndims(ts.Data)-1]),n,[]);end
        actual=[actual double(x)]; %#ok<AGROW>
    end
    expected=[ref(:,18:24) ref(:,15:17) ref(:,25:31)];
    assert(isequal(size(actual),size(expected)),'Output dimensions differ for %s',scenario);
    same_nan=isequal(isnan(actual),isnan(expected));
    error=abs(actual-expected);error(isnan(error))=0;
    peak=max(error,[],1);
    exact_status=isequal(actual(:,8:10),expected(:,8:10)) && isequal(actual(:,16:17),expected(:,16:17));
    passed=same_nan && all(peak<1e-6) && exact_status;
    results(k).scenario=scenario;results(k).samples=n;results(k).max_absolute_error=max(peak);
    results(k).per_channel_max=peak;results(k).nan_mask_matches=same_nan;
    results(k).exact_state_and_flags=exact_status;results(k).passed=passed;
    fprintf('%s samples=%d max_error=%.12g exact_status=%d pass=%d\n',scenario,n,max(peak),exact_status,passed);
    if ~passed
        writematrix([t actual expected],fullfile(root,'verification','simulink',[scenario '_mismatch.csv']));
    end
end
fid=fopen(fullfile(root,'verification','simulink','cpp_simulink_comparison.json'),'w');
fprintf(fid,'%s',jsonencode(results,'PrettyPrint',true));fclose(fid);
% Restore the delivered model to the nominal demonstration configuration.
[ctl,cfg_vec,initial_context]=thrust_altitude_model_params;
mw=get_param(mdl,'ModelWorkspace');assignin(mw,'ctl',ctl);assignin(mw,'cfg_vec',cfg_vec);assignin(mw,'initial_context',initial_context);
set_param(mdl,'StopTime','44.99');load_thrust_altitude_demo;save_system(mdl);
assert(all([results.passed]),'C++ / Simulink comparison failed; see JSON and mismatch CSV.');
fprintf('ALL_CPP_SIMULINK_COMPARISONS_PASSED\n');
end
