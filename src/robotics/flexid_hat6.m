function Xi_hat = flexid_hat6(xi)
%FLEXID_HAT6 se(3) matrix representation of a 6D twist/strain vector.
%   xi = [omega; v]. The result is [hat(omega), v; 0 0 0 0].
Xi_hat = hat_SE3_(xi(:));
end
