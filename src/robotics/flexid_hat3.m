function S = flexid_hat3(w)
%FLEXID_HAT3 Skew-symmetric matrix for a 3-vector.
%   S = flexid_hat3(w) returns the matrix such that S*v = cross(w,v).
S = hat_(w(:));
end
