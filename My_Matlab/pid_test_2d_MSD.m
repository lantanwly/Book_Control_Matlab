clear all;close all;clc;
%%%%系统建模
m=1;
k=1;
b=0.5;
%定义状态空间
A=[0 1;-k/m -b/m];
B=[0;1/m];
C=[1 0;0 1]; %观测量
D=[0 0];
%获取x和u的维度
n=size(A,1);
p=size(B,2);


%将系统离散化
Ts=0.1;
sysd=c2d(ss(A,B,C,D),Ts);
A=sysd.a;
B=sysd.b;
C=sysd.c;
D=sysd.d;

%初始化
rd=[0;0]; %目标量
x0=[1 ; 0];
u0=0;
N=100; %最大迭代步数
x=x0;
u=u0;
y=C*x0; %初始化y值

%需要矩阵存储历史值
x_history=zeros(n,N);
y_history=zeros(n,N);
u_history=zeros(p,N);

x_history(:,1)=x0;
y_history(:,1)=C*x0;
u_history(:,1)=u0;

%反馈增益计算
k=[0.1 5];
Kp=10;
Ki=1;
Kd=1;
e_prev_1=0;
e_prev_2=0;

%计算x和u的值
for i=1:N
    % u=-k*x;
    x=A*x+B*u;
    y=C*x;
    %更新u的值
    % [u]=PID_Controller(u,rd,y,Kp,Ki,Kd,Ts);
        %计算误差
    e_current=rd(1)-y(1); %不能这么写，因为上一次的e_prev_1和e_prev_2都没存下来
    %计算u_delta
    u_delta=Kp*(e_current-e_prev_1)+Ki*Ts*e_current+Kd/Ts*(e_current-2*e_prev_1+e_prev_2);
    %更新u的值
    u=u+u_delta;
    %注意顺序
    e_prev_2=e_prev_1; %e(k-2)
    e_prev_1=e_current; %e(k-1)
    x_history(:,i+1)=x;
    y_history(:,i+1)=y;
    u_history(:,i+1)=u;
end

%%%%画图
subplot(2,1,1);
for i=1:n
    plot(y_history(i,:));
    hold;
end
legend(num2str((1:n)',"y%d"));
xlim([1,N]);
grid on;


subplot(2,1,2);
for i=1:p
    plot(u_history(i,:));
    hold;
end
legend(num2str((1:p)',"u%d"));
xlim([1,N]);
grid on;
