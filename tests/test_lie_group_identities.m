function test_lie_group_identities()
%TEST_LIE_GROUP_IDENTITIES Check basic SO(3)/SE(3) utility consistency.
startup_flexid;
v = [0.2; -0.4; 0.7];
S = hat_(v);
assert(norm(S + S.', 'fro') < 1e-12, 'hat_(v) must be skew-symmetric.');
assert(norm(anti_hat_(S) - v) < 1e-12, 'anti_hat_(hat_(v)) must equal v.');
R = Exp_SO3_(v);
assert(norm(R.'*R - eye(3), 'fro') < 1e-10, 'Exp_SO3_ must return an orthonormal matrix.');
assert(abs(det(R) - 1) < 1e-10, 'Exp_SO3_ must return det(R)=1.');
end
