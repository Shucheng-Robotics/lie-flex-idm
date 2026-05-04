function [R, r] = flexid_split_transform(g)
%FLEXID_SPLIT_TRANSFORM Split an SE(3) homogeneous transform into R and r.
R = g(1:3,1:3);
r = g(1:3,4);
end
