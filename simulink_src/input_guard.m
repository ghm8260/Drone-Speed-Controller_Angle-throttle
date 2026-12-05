function [ctx,valid,dt,q_actual,cos_actual] = input_guard(state,request,reset,initial_u,previous,cfg)
%#codegen
% Mirrors Controller::reset and the checks/entry portion of Controller::step.
ctx = previous; valid = 0.0; dt = 0.01;
q_actual = [1;0;0;0]; cos_actual = 1;
positive = cfg; positive(21) = 1;
cfg_ok = all(isfinite(positive)) && all(positive>0) && isfinite(cfg(21)) && cfg(21)>=0 ...
    && cfg(3)<cfg(2) && cfg(2)<cfg(4) && cfg(4)<=1 && cfg(5)<cfg(6) ...
    && cfg(6)<85*pi/180 && cfg(23)<cfg(1) && cfg(10)>cfg(9)+cfg(11);
state_ok = all(isfinite(state)) && state(9)~=0 && state(2)<=state(1) ...
    && state(1)-state(2)<=cfg(25) && abs(sum(state(5:8).^2)-1)<=0.02;
if reset ~= 0
    if ~cfg_ok, ctx(8)=4;ctx(9)=1;return;end
    if ~state_ok || ~isfinite(initial_u) || initial_u<cfg(3) || initial_u>cfg(4)
        ctx(8)=4;ctx(9)=2;return;
    end
    q_actual = state(5:8)/sqrt(sum(state(5:8).^2));
    cos_actual = 1-2*(q_actual(2)^2+q_actual(3)^2);
    if cos_actual<cos(cfg(5)),ctx(8)=4;ctx(9)=4;return;end
    ctx=[q_actual;initial_u;state(1);0;1;0;q_actual;0;0;0;0;0;0];
    return; % reset initializes; next sample executes step
end
if ctx(8)==4 || ctx(8)==0,return;end
if ~cfg_ok,ctx(8)=4;ctx(9)=1;return;end
request_ok=all(isfinite(request)) && request(1)==0 && request(2)==0 ...
    && -request(3)>=cfg(3) && -request(3)<=cfg(4);
if ~request_ok || ~state_ok,ctx(8)=4;ctx(9)=2;return;end
dt=state(1)-ctx(6);
if ~(dt>0 && dt<=cfg(26)),ctx(8)=4;ctx(9)=3;dt=0.01;return;end
ctx(6)=state(1);
q_actual=state(5:8)/sqrt(sum(state(5:8).^2));
cos_actual=1-2*(q_actual(2)^2+q_actual(3)^2);
if cos_actual<cos(cfg(6)),ctx(8)=4;ctx(9)=4;return;end
u=-request(3);
delta=request(5)-ctx(18);
delta=delta-round(delta/(2*pi))*2*pi;
if ctx(19)==0 || abs(u-ctx(17))>1e-9 || abs(delta)>1e-9
    ctx(10:13)=ctx(1:4);ctx(14)=state(1);ctx(15)=0;ctx(16)=0;
    ctx(8)=1;ctx(17)=u;ctx(18)=request(5);ctx(19)=1;
end
if ctx(8)~=3 && state(1)-ctx(14)>cfg(10),ctx(8)=4;ctx(9)=5;return;end
valid=1.0;
end
