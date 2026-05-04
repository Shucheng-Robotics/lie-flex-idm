function xi = flexid_vee6(Xi_hat)
%FLEXID_VEE6 Inverse of flexid_hat6.
%   xi = [omega; v].
omega = anti_hat_(Xi_hat(1:3,1:3));
v = Xi_hat(1:3,4);
xi = [omega; v];
end
