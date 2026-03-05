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

%%% PID 参数设计 (示例值，需根据系统调谐)
Kp = 10;   % 比例增益
Ki = 1;    % 积分增益
Kd = 1;    % 微分增益
% 参考值 (假设跟踪位置到 0)
xd = 0;
% PID 初始化
e_prev = 0;      % 前一误差
e_prev2 = 0;     % 前二误差
integral = 0;    % 积分项
u_prev = u0;     % 前一控制输入

%%%开始循环
for k=1:k_steps
    % 计算误差 (位置误差)
    e = xd - x(1);
    % PID 控制律 (离散形式)
    % u[k] = u[k-1] + Kp*(e[k] - e[k-1]) + Ki*Ts*e[k] + Kd/Ts*(e[k] - 2*e[k-1] + e[k-2])
    delta_u = Kp * (e - e_prev) + Ki * Ts * e + Kd / Ts * (e - 2 * e_prev + e_prev2);
    u = u_prev + delta_u;
    % 更新历史
    e_prev2 = e_prev;
    e_prev = e;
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