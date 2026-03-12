%输出MPC二次线性规划结果
function [U,u0]=f3_mpc_output(x,H,F,p,iters)
    option=optimset("MaxIter",iters);
    % quadprog(H,f,A,b,Aeq,beq,lb,ub,x0,options)
    [U,~,~,~,~]=quadprog(H,F*x,[],[],[],[],[],[],[],option);
    u0=U(1:p,:);
end