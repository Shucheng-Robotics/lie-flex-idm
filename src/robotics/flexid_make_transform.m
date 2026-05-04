function g = flexid_make_transform(R, r)
%FLEXID_MAKE_TRANSFORM Create an SE(3) homogeneous transform from R and r.
if nargin < 2
    error('flexid_make_transform requires R and r.');
end
g = [R, r(:); 0 0 0 1];
end
