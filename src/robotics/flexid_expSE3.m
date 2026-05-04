function g = flexid_expSE3(xi)
%FLEXID_EXPSE3 Exponential map from se(3) vector coordinates to SE(3).
%   g = flexid_expSE3([omega; v]) returns a homogeneous transform.
xi = xi(:);
g = Exp_SE3_(xi(1:3), xi(4:6));
end
