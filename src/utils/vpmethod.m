%vpmethod
function [a,x,n] = vpmethod(A,x0,maxit,tol)
if nargin == 3
    tol = 1.0e-6;
elseif nargin == 2
    maxit = 1000;
    tol = 1.0e-6;
end
[L,U,P] = lu(A);
a0 = 0;
y = utri(U,ltri(L,P*x0));
a = max(abs(y));
x = y / a;
n = 1;
while (abs(a - a0) > tol) && (n < maxit)
    a0 = a;
    x0 = x;
    y = ltri(L,P*x0);
    y = utri(U,y);
    a = max(abs(y));
    x = y / a;
    n = n + 1;
end
a = 1 / a;
if (n >= maxit)
    disp(['迭代步数大于',num2str(maxit),'收敛太慢了！']);
else
    disp(['反幂法迭代',num2str(n),'步收敛']);
end