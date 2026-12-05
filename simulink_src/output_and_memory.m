function [q_d,thrust_body,valid_out,phase_error,diagnostics,memory] = output_and_memory(guard_ctx,ctx,valid,q_new,u_new,i_new,v_sp,a_sp,u_vertical,compensation,fraction,limited,paused)
%#codegen
q_d=nan(4,1);thrust_body=nan(3,1);valid_out=valid;
diagnostics=zeros(7,1);memory=guard_ctx;phase_error=guard_ctx(8:9);
if valid
    memory=ctx;memory(1:4)=q_new;memory(5)=u_new;memory(7)=i_new;
    q_d=q_new;thrust_body=[0;0;-u_new];phase_error=ctx(8:9);
    diagnostics=[v_sp;a_sp;u_vertical;compensation;fraction;double(limited);double(paused)];
end
end
