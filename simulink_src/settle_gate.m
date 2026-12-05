function [ctx,paused] = settle_gate(previous,q_goal,q_actual,h_error,v_up,compensation,u_req,angle_limited,fraction,may_progress,dt,cfg)
%#codegen
ctx=previous;
entered=ctx(8)==1 && fraction>=1;
if entered,ctx(8)=2;end
if ctx(8)==2
    tracking=2*acos(min(max(abs(sum(q_goal.*q_actual)),0),1));
    ready=~angle_limited && tracking<=cfg(15) && abs(h_error)<=cfg(16) ...
        && abs(v_up)<=cfg(17) && abs(compensation-u_req)<=cfg(18) && abs(ctx(5)-u_req)<=cfg(18);
    if ready && ~entered,ctx(16)=ctx(16)+dt;else,ctx(16)=0;end
    if ctx(16)>=cfg(11),ctx(8)=3;end
end
paused=double(ctx(8)==1 && ~may_progress);
end
