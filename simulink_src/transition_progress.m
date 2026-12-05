function [ctx,fraction,may_progress] = transition_progress(previous,q_actual,h_error,v_up,dt,cfg)
%#codegen
ctx=previous;
tracking=2*acos(min(max(abs(sum(ctx(1:4).*q_actual)),0),1));
may_progress=double(tracking<=cfg(12) && abs(h_error)<=cfg(13) && abs(v_up)<=cfg(14));
if ctx(8)==1 && may_progress,ctx(15)=min(cfg(9),ctx(15)+dt);end
fraction=min(max(ctx(15)/cfg(9),0),1);
end
