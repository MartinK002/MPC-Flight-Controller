function R_NED2b = rotmat_NED_2_body(phi, theta, psi)
%ROTMAT_NED_2_BODY Summary of this function goes here
%   Detailed explanation goes here
R_NED2b = eul2rotm([psi, theta, phi], 'ZYX')';
end

