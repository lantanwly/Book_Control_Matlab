%清除内存和工作区
clear all;close all;clc;
%%%%定义系统参数A%%%%%
%质量
m=1;
%弹性系数
k=1;
%阻尼系数
b=0.5;
%定义系统状态空间
A=[0 1;-k/m -b/m]; %n x n
B=[0 ; 1/m]; % n x p
C=[0 0;0 0]; % n x n
D=[0 ; 0]; % n x p
%获取A维度
n=size(A,1);
%获取输入维度
p=size(B,2);

%%%%%%系统离散
Ts=0.1;
sysd=c2d(ss(A,B,C,D),Ts);
%%%提取离散系统矩阵
A=sysd.a;
B=sysd.b;

%%%系统初始化
x0=[1;0];u0=0;
x=x0;u=u0;

%%%记录过程变量
%步数
k_steps=100;
x_history=zeros(n,k_steps);
u_history=zeros(p,k_steps);
%插入第一个值
x_history(:,1)=x;
u_history(:,1)=u;

%%% 双PID 参数设计 (内外环)
% 外环 (位置控制，输出速度参考) - 降低增益以提高稳定性
Kp_pos = 1;   % 比例增益 (降低)
Ki_pos = 0.1; % 积分增益 (降低)
Kd_pos = 0;   % 微分增益 (设为0避免振荡)
% 内环 (速度控制，输出力) - 降低增益
Kp_vel = 5;   % 比例增益 (降低)
Ki_vel = 0.5; % 积分增益 (降低)
Kd_vel = 0.5; % 微分增益 (降低)

% 参考值
xd_pos = 0;   % 位置参考
xd_vel = 0;   % 速度参考 (外环输出会覆盖)

% PID 初始化 (外环)
e_pos_prev = 0;
e_pos_prev2 = 0;
integral_pos = 0;
v_ref_prev = 0;  % 速度参考历史

% PID 初始化 (内环)
e_vel_prev = 0;
e_vel_prev2 = 0;
integral_vel = 0;
u_prev = u0;

%%%开始循环
for k=1:k_steps
    % 外环: 位置控制，计算速度参考
    e_pos = xd_pos - x(1);
    delta_v_ref = Kp_pos * (e_pos - e_pos_prev) + Ki_pos * Ts * e_pos + Kd_pos / Ts * (e_pos - 2 * e_pos_prev + e_pos_prev2);
    v_ref = v_ref_prev + delta_v_ref;
    % 更新外环历史
    e_pos_prev2 = e_pos_prev;
    e_pos_prev = e_pos;
    v_ref_prev = v_ref;

    % 内环: 速度控制，计算输入 u
    e_vel = v_ref - x(2);
    delta_u = Kp_vel * (e_vel - e_vel_prev) + Ki_vel * Ts * e_vel + Kd_vel / Ts * (e_vel - 2 * e_vel_prev + e_vel_prev2);
    u = u_prev + delta_u;
    % 添加输入饱和，防止发散
    u = max(min(u, 5), -5);  % 限制 u 在 [-5, 5]
    % 更新内环历史
    e_vel_prev2 = e_vel_prev;
    e_vel_prev = e_vel;
    u_prev = u;

    % 计算系统响应
    x = A * x + B * u;
    % 记录
    x_history(:,k+1) = x;
    u_history(:,k) = u;
end

%%%画图x
subplot(2,1,1);
for i=1:n
    plot(x_history(i,:));
    hold;
end
legend(num2str((1:n)','x %d'));
xlim([1,k_steps]);
grid on

%画出u
subplot(2,1,2);
for i=1:p
    stairs(u_history(i,:));
    hold;
end
legend(num2str((1:p)','u %d'));
xlim([1,k_steps]);
grid on