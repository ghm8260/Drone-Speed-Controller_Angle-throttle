fprintf('MATLAB_VERSION=%s\n', version);
disp(ver('simulink'));
fprintf('SIMULINK_LICENSE=%d\n', license('test','Simulink'));
fprintf('STATEFLOW_LICENSE=%d\n', license('test','Stateflow'));
disp(mex.getCompilerConfigurations('C++','Selected'));
fprintf('MATLAB_ENVIRONMENT_PROBE_DONE\n');
