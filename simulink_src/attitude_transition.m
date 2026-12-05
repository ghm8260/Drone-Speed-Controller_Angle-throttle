function q_new = attitude_transition(ctx,q_goal,smooth,dt,cfg)
%#codegen
% Only quaternion SLERP / geodesic rate limiting is implemented here.
if ctx(8)==1,desired=slerp_local(ctx(10:13),q_goal,smooth);else,desired=q_goal;end
angle=2*acos(min(max(abs(sum(ctx(1:4).*desired)),0),1));
fraction=1;
if angle>1e-12,fraction=min(1,cfg(7)*dt/angle);end
q_new=slerp_local(ctx(1:4),desired,fraction);
end
function q=slerp_local(a,b,fraction)
d=sum(a.*b);
if d<0,b=-b;d=-d;end
d=min(max(d,0),1);
if d>0.9995
    q=a+fraction*(b-a);
else
    angle=acos(d);
    q=sin((1-fraction)*angle)/sin(angle)*a+sin(fraction*angle)/sin(angle)*b;
end
q=q/sqrt(sum(q.^2));
end
