function profile=px4_current_setup(model)
% Refresh YAML; compile current C++ only when its inputs changed.
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
src=fileparts(mfilename('fullpath'));
if ispc
    linuxRoot='/home/ghm8260/Px4_velocity';
    cmd=sprintf('wsl.exe -d Ubuntu-22.04 -- python3 "%s/simulink_src/executable/prepare_runtime.py"',linuxRoot);
else
    cmd=sprintf('python3 "%s"',fullfile(src,'prepare_runtime.py'));
end
[status,message]=system(cmd);assert(status==0,'Profile refresh failed: %s',message);
profile=jsondecode(fileread(fullfile(src,'runtime_profile.json')));
cfg=profile.config_values(:)';
cache=fullfile(tempdir,'Px4_velocity_current_mex');
if ~exist(cache,'dir'),mkdir(cache);end
addpath(src,cache);
Simulink.fileGenControl('set','CacheFolder',fullfile(cache,'simcache'), ...
    'CodeGenFolder',fullfile(cache,'codegen'),'createDir',true);
files=[dir(fullfile(src,'*.hpp'));dir(fullfile(src,'*.cpp')); ...
    dir(fullfile(root,'verification','aero_support25','controller','*.hpp'))];
hash=java.security.MessageDigest.getInstance('SHA-256');
for k=1:numel(files)
    hash.update(uint8(fileread(fullfile(files(k).folder,files(k).name))));
end
hash.update(uint8(version));
fingerprint=lower(reshape(dec2hex(typecast(hash.digest(),'uint8'),2)',1,[]));
stamp=fullfile(cache,'build_hash.txt');
gcc='C:\msys64\ucrt64\bin\g++.exe';
if ispc && exist(gcc,'file')
    % Process-local PATH; no global compiler settings or software installation.
    toolbin=fileparts(gcc);
    if ~contains(getenv('PATH'),toolbin),setenv('PATH',[toolbin ';' getenv('PATH')]);end
end
names={'px4_current_core','px4_reduced_plant'};
needed=~exist(stamp,'file');
if ~needed,needed=~strcmp(strtrim(fileread(stamp)),fingerprint);end
for k=1:2,needed=needed||~exist(fullfile(cache,[names{k} '.' mexext]),'file');end
if needed
    clear px4_current_core px4_reduced_plant
    core=fullfile(root,'verification','aero_support25','controller');
    for k=1:2
        outfile=fullfile(cache,[names{k} '.' mexext]);
        if ispc && exist(gcc,'file')
            lib=fullfile(matlabroot,'extern','lib','win64','mingw64');
            args={gcc,'-std=c++17','-O2','-shared','-static-libgcc','-static-libstdc++', ...
                '-DMATLAB_MEX_FILE','-DMX_COMPAT_64',['-I' src],['-I' core], ...
                ['-I' fullfile(matlabroot,'extern','include')],['-I' fullfile(matlabroot,'simulink','include')], ...
                fullfile(src,[names{k} '.cpp']),fullfile(lib,'libmex.lib'),fullfile(lib,'libmx.lib'), ...
                fullfile(lib,'mexFunction.def'),'-o',outfile};
            quoted=cellfun(@(a)['"' a '"'],args,'UniformOutput',false);
            [code,output]=system(strjoin(quoted,' '));
            assert(code==0,'C++ S-function build failed: %s',output);
        else
            mex('-R2017b','CXXFLAGS=$CXXFLAGS -std=c++17', ...
                ['-I' core],['-I' src],['-I' fullfile(matlabroot,'simulink','include')], ...
                fullfile(src,[names{k} '.cpp']),'-outdir',cache,'-output',names{k});
        end
    end
    fid=fopen(stamp,'w');fprintf(fid,'%s\n',fingerprint);fclose(fid);
end
get=@(key)cfg(strcmp(profile.config_names,key));
assignin('base','PV_config',cfg);
assignin('base','PV_dt',get('control_period_s'));
assignin('base','PV_request',[0 0 -get('target_collective') get('target_height_m') get('target_yaw_deg')*pi/180]);
assignin('base','PV_initial_u',get('initial_collective'));
% Scenario settings only; never write them into the controller's YAML.
if ~evalin('base','exist(''PV_plant'',''var'')'),assignin('base','PV_plant',[60 0 .25]);end
assignin('base','PV_schema',profile);
if nargin>0 && ~isempty(model) && bdIsLoaded(model)
    set_param(model,'FixedStep','PV_dt');
end
end
