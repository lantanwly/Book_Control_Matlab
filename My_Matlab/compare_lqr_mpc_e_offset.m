% 对比 LQR 与 MPC 控制（带偏差状态）
% 结果在同一张图上展示

clear; close all; clc;

%%%% 定义系统参数 %%%%
% 质量
m = 1;
% 弹性系数
k = 1;
% 阻尼系数
b = 0.5;

% 定义连续系统状态空间
A = [0 1; -k/m -b/m];
B = [0; 1/m];
C = [0 0; 0 0];
D = [0; 0];

% 离散化
Ts = 0.1;
sysd = c2d(ss(A,B,C,D), Ts, "zoh");
A = sysd.A;
B = sysd.B;

% 权重
S = [1 0; 0 1];
Q = [1 0; 0 1];
R = 0.1;

% 偏差状态
xd = [0; 0];
d = size(xd,1);
Ad = eye(d) * 0.9;   % 与 lqr_tracking_e_offset_MSD.m 保持一致

% 初始状态
x0 = [1; 0];
u0 = 0;
Xa0 = [x0; xd];

% 扩展系统
n = size(A,1);
p = size(B,2);
Aa = [A zeros(n,d); zeros(d,n) Ad];
Ba = [B; zeros(d,1)];
Ca = [eye(n) -eye(d)];
Sa = Ca' * S * Ca;
Qa = Ca' * Q * Ca;
Ra = R;

% 运行步数
k_steps = 200;

%% 1) LQR 控制
x = x0;
xd = xd;
Xa = Xa0;
u = u0;

x_history_lqr = zeros(n, k_steps+1);
u_history_lqr = zeros(p, k_steps);
x_history_lqr(:,1) = x;

% 设计增益
F_lqr = f1_lqr_gain_new(Aa, Ba, Qa, Ra, Sa, k_steps);

for k = 1:k_steps
   

    % 系统更新
    x = A * x + B * u;
    xd = Ad * xd;
    Xa = [x; xd];
     % 控制律
    
    u = -F_lqr * Xa;

    % 记录
    x_history_lqr(:,k+1) = x;
    
    
u_history_lqr(:,k) = u;
end

%% 2) MPC 控制
x = x0;
xd = xd;
Xa = Xa0;
u=u0;

x_history_mpc = zeros(n, k_steps+1);
u_history_mpc = zeros(p, k_steps);
x_history_mpc(:,1) = x;

% 计算MPC矩阵
[Phi, Gamma, Omega, Psi, F_mpc, H] = f2_mpc_matrics(Aa, Ba, Qa, Sa, Ra, 3);

for k = 1:k_steps
    
    % 系统更新
    x = A * x + B * u;
   

    xd = Ad * xd;
    Xa = [x; xd];
     % 计算 MPC 控制量
    [U,u] = f3_mpc_output(Xa, H, F_mpc, p, 100);

    % 记录
    x_history_mpc(:,k+1) = x;
    
    u_history_mpc(:,k) =u;
end

%% 绘图对比
figure;

% 状态对比
subplot(2,1,1);
plot(0:k_steps, x_history_lqr(1,:), 'b-', 0:k_steps, x_history_mpc(1,:), 'r--', ...
     0:k_steps, x_history_lqr(2,:), 'c-', 0:k_steps, x_history_mpc(2,:), 'm--', 'LineWidth', 1.2);
legend('x_1 LQR', 'x_1 MPC', 'x_2 LQR', 'x_2 MPC', 'Location', 'best');
title('状态比较: LQR vs MPC');
xlabel('步数 k');
ylabel('状态');
grid on;

% 控制量对比
subplot(2,1,2);
plot(1:k_steps, u_history_lqr, 'b-', 1:k_steps, u_history_mpc, 'r--', 'LineWidth', 1.2);
legend('u LQR', 'u MPC', 'Location', 'best');
title('控制输入比较: LQR vs MPC');
xlabel('步数 k');
ylabel('控制输入 u');
grid on;
