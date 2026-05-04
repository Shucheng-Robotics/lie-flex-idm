% Linearity stability analysis of Euler beam model
% With a fluid model lack of pressure and gravity

function [a,x] = eigen(A,maxit,tol)
%a(i,1)为第i个特征值，x(:,i)为第i个特征值对应的特征向量
if nargin == 2
    tol = 1.0e-6;
elseif nargin == 1
    maxit = 1000;
    tol = 1.0e-6;
end
A0 = A;
a0 =diag(A);
[Q,R] = qr(A);
A = R*Q;
a = diag(A);
n = 1;
while (max(abs(a-a0)) > tol) && (n <= maxit)
    a0 = a;
    [Q,R] = qr(A);
    A = R*Q;
    a = diag(A);
    n = n + 1;
end
if (n > maxit)
    disp(['迭代步数大于',num2str(maxit),'收敛太慢了！']);
else
    disp(['QR方法迭代',num2str(n),'步收敛']);
    n = size(a,1);
    x = zeros(n);
    for i = 1:n
        x0 = ones(n,1);
        [b,x0] = vpmethod(A0-a(i,1)*eye(n),x0,maxit,tol);
        x(:,i) = x0;
        a(i,:) = a(i,:) + b;
    end
end

