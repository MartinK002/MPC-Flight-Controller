function v_rot = quat_rotate(q, v)
% q = [q0; q1; q2; q3]  (scalar-first convention)
% v = [vx; vy; vz]

q0 = q(1);
qv = q(2:4);

v_rot = v + 2*q0*cross(qv, v) + 2*cross(qv, cross(qv, v));
end