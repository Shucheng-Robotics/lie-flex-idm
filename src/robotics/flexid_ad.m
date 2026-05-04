function A = flexid_ad(xi)
%FLEXID_AD Small-adjoint matrix for se(3) vector coordinates.
%   xi = [omega; v].
A = ad_(xi(:));
end
