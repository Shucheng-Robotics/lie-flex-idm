function Ad = flexid_adjointSE3(g)
%FLEXID_ADJOINTSE3 Adjoint matrix of an SE(3) transform.
%   Supports either a 4x4 homogeneous matrix or R,r pair:
%       Ad = flexid_adjointSE3(g)
R = g(1:3,1:3);
r = g(1:3,4);
Ad = Ad_g_(R,r);
end
