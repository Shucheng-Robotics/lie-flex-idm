function q = flexid_rot_to_quat(R)
%FLEXID_ROT_TO_QUAT Convert rotation matrix to scalar-first quaternion.
q = matrice_to_quaternion(R);
q = q(:);
end
