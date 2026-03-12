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
sysd=c2d(ss(A,B,C,D),Ts,"zoh");
%%%提取离散系统矩阵
A=sysd.a;
B=sysd.b;

%%%权重设计
S=[1 0;0 1];
Q=[1 0;0 1];
R=0.1;

%%%系统初始化
xd=[0;0];
d=size(xd,1);
Ad=eye(d);
x0=[1;0];u0=0;
x=x0;u=u0;
Xa=[x;xd];
Aa=[A zeros(n,d);zeros(d,n) Ad];
Ba=[B;zeros(d,1)];
Ca=[eye(n) -eye(d)];
Sa=Ca'*S*Ca;
Qa=Ca'*Q*Ca;
Ra=R;

%%%记录过程变量
%步数
k_steps=200;
x_history=zeros(n,k_steps);
u_history=zeros(p,k_steps);
%插入第一个值
x_history(:,1)=x;
u_history(:,1)=u;
%控制区间
N=k_steps;
%计算反馈增益F
% [F]=f1_lqr_gain_new(Aa,Ba,Qa,Ra,Sa,N);
% f=[1 1]; %P控制
[Phi,Gamma,Omega,Psi,F,H]=f2_mpc_matrics(Aa,Ba,Qa,Sa,Ra,10);
%显式对称化
H=(H+H')/2;

%%%开始循环
for k=1:k_steps
%更新输入
[U,u]=f3_mpc_output(Xa,H,F,p,200);
%计算系统响应
x=A*x+B*u;
xd=Ad*xd;
Xa=[x;xd];
%记录对弈x
x_history(:,k+1)=x;
u_history(:,k)=u;
end

%%%画图x
subplot(2,1,1);
for i=1:n
    plot(x_history(i,:));
    hold; %视图保留和叠加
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


