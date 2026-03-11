%%%%计算输出F矩阵和H矩阵,及中间计算矩阵
function [Phi,Gamma,Q_bar,R_bar,F,H]=f2_mpc_matrics(A,B,Q,S,N)
    %获取x和u的维度
    n=size(A,1);
    p=size(B,2);
    %初始化Phi和Gamma举证
    Phi=zeros(N_P*n,n);
    Gamma=zeros(N_P*n,N*p);
    %构造Q_bar和R_bar
    %构造Q_bar含Q的部分
    Q_bar=kron(eye(N_P-1),Q);
    %加入Q_bar含S的部分
    Q_bar=blkdiag(Q_bar,S); 
    %构造R_bar
    R_bar=kron(eye(N_P),R);
    %使用临时变量
    tmp=eye(n);
    for i=1:N_P
        %第(i-1)*n+1到i*n行填上A^i
        Phi((i-1)*n+1:i*n,:)=tmp*A;
        %构造Gamma矩阵
        if(i==1)
            tmp_Gamma=Gamma(1:n,1:end-p);
        else
            tmp_Gamma=Gamma((i-2)*n+1:(i-1)*n,1:end-p);
        end
        %拼接更新Gamma矩阵
        Gamma((i-1)*n+1:i*n,:)=[tmp*B, tmp_Gamma ];
    end
    F=Phi'*Q_bar*Gamma;
    H=Gamma'*Q_bar*Gamma+R_bar;
end