%% 输入：系统矩阵 A，B； 权重矩阵 Q，R，S
%% 输出：反馈增益矩阵 F

function [F] = f1_lqr_gain_new(A, B, Q, R, S)
    %计算A的维度
    n=size(A,1);
    %计算u的维度
    p=size(B,2);
    %终值代价矩阵
    P_terminal=S;
    %最大迭代次数
    max_iterations=200;
    %实际误差初始化
    difference=Inf;
    %误差阈值
    torrence=1e-3;
    %定义迭代矩阵,初值为S
    P_prev=P_terminal;
    %初始化一个F_current,用于更新difference
    F_current=inf(p,n);
    %迭代变量
    iter=1;

    while difference>torrence
        %如果超过迭代此时，退出循环
        if iter>max_iterations
            error('Maximum Number of Iterations Exceeded');
        end
        F_prev=F_current;
        %更新F的当前值
        F_current=((B'*P_prev*B+R)^(-1))*B'*P_prev*A;
        %更新P_current
        P_current=(A-B*F_current)'*P_prev*(A-B*F_current)+F_current'*R*F_current+Q;
        %更新下一次P_prev
        P_prev=P_current;
        %更新difference
        difference=max(abs(F_current(:)-F_prev(:)));
        %迭代次数
        iter=iter+1;
    end

    % 输出系统迭代步
    fprintf('No. of Iteration is %d \n', iter);
    % 模块输出：系统增益 F
    F = F_current;
end
