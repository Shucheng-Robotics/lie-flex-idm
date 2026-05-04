function R = flexid_quat_to_rot(q)
%FLEXID_QUAT_TO_ROT Convert scalar-first quaternion [q0 q1 q2 q3]' to R.
R = quaternion_to_matrice(q(:));
end
