%%%%PID控制器设计
%%%输入：
%%%    Rd-参考值
%%%    Fb-反馈量
%%%    Kp,Ki,Kd
%%%    Ts
%%%%%%%%%%%%%%%%%%


function [u]=PID_Controller(u_prev,Rd,Fb,Kp,Ki,Kd,Ts)
    %计算误差
    e_current=Rd(1)-Fb(1); %不能这么写，因为上一次的e_prev_1和e_prev_2都没存下来
    %计算u_delta
    u_delta=Kp*(e_current-e_prev_1)+Ki*Ts*e_current+Kd/Ts*(e_current-2*e_prev_1+e_prev_2);
    %更新u的值
    u=u_prev+u_delta;
    e_prev_1=e_current; %e(k-1)
    e_prev_2=e_prev_1; %e(k-2)

end