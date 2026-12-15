function verify_runtime_guards
px4_current_setup('');
mdl='PV_Parameter_Guards';if bdIsLoaded(mdl),close_system(mdl,0);end
new_system(mdl);
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','PV_dt','StopTime','0');
failed=false;
try
 add_block('simulink/User-Defined Functions/S-Function',[mdl '/Core'],'FunctionName','px4_current_core','Parameters','single(PV_config)');
 set_param(mdl,'SimulationCommand','update');
catch ex
 failed=contains(ex.message,'parameter count');
end
assert(failed,'Core parameter type was not rejected');
if getSimulinkBlockHandle([mdl '/Core'])~=-1,delete_block([mdl '/Core']);end
failed=false;
try
 add_block('simulink/User-Defined Functions/S-Function',[mdl '/Plant'],'FunctionName','px4_reduced_plant','Parameters','PV_config, ''bad''');
 set_param(mdl,'SimulationCommand','update');
catch ex
 failed=contains(ex.message,'parameter type or size');
end
assert(failed,'Plant parameter type was not rejected');
close_system(mdl,0);
fprintf('MEX_PARAMETER_GUARDS_PASS\n');
end
