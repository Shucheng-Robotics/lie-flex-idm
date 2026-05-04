function xi = flexid_logSE3(g)
%FLEXID_LOGSE3 Logarithm map from SE(3) matrix to se(3) vector coordinates.
%   xi = [omega; v].
R = g(1:3,1:3);
r = g(1:3,4);
xi = Log_SE3_(R,r);
end
