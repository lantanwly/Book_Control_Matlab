%% 输入：系统矩阵 A，B； 权重矩阵 Q，R，S
%% 输出：反馈增益矩阵 F

function [F] = f1_lqr_gain_old(A, B, Q, R, S)

    % 计算系统矩阵维度，num_states
    num_states = size(A, 1);
    % 系统终值代价权重矩阵，定义为 P_terminal
    P_terminal = S;
    % 定义最大迭代次数，用于限制程序运行时间
    max_iterations = 200;
    % 初始化矩阵 P_matrix 为0矩阵，后续用于存放计算得到的一系列矩阵 P[k]
    P_matrix = zeros(num_states, num_states * max_iterations);
    % 初始化矩阵 P_matrix 的第一个位置为 P_terminal
    P_matrix(:, 1:num_states) = P_terminal;
    % 定义 P_prev 的初值为 P_terminal，即当 iter=1 时
    P_prev = P_terminal;
    % 定义系统稳态误差阈值，用于判断系统是否到达稳态
    tolerance = 1e-3;
    % 初始化系统误差为无穷
    difference = Inf;
    % 初始化系统反馈增益为无穷
    F_current = Inf;
    % 初始化系统迭代步
    iter = 1;

    % 判断系统是否达到稳态，即相邻步的增益差是否小于预设阈值，如达到稳态跳出 while 循环
    while difference > tolerance
        % 将系统增益 F_current 赋值给 F_prev，此步骤用于判断系统是否达到稳态
        F_prev = F_current;
        % 计算 F_current
        F_current = (R + B' * P_prev * B) \ B' * P_prev * A;
        % 计算 P_current
        P_current = (A - B * F_current)' * P_prev * (A - B * F_current) + (F_current)' * R * (F_current) + Q;
        % 将 P_current 矩阵存入 P_matrix 的相应位置
        P_matrix(:, num_states * iter - num_states + 1:num_states * iter) = P_current;
        % 更新 P_prev，用于下一次迭代
        P_prev = P_current;
        % 计算系统相邻步增益差值
        difference = max(abs(F_current(:) - F_prev(:))); %展开为向量，找最大值
        % 迭代步加 1
        iter = iter + 1;
        % 如程序超过预设最大迭代步，则报错
        if iter > max_iterations
            error('Maximum Number of Iterations Exceeded');
        end

    end

    % 输出系统迭代步
    fprintf('No. of Iteration is %d \n', iter);
    % 模块输出：系统增益 F
    F = F_current;
end
