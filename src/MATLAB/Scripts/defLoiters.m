loitPoints = waypoints(:, 2:3);
loitStartPoint = [];
loitRadii = [50 50];
numOrbits = [2 3];

for i = 1:size(loitPoints, 2)
    
    v = segment(1).endPoint - segment(1).startPoint;
    v = v/norm(v,2);
    startPoint = loitRadii(i) * v - segment(1).endPoint;
    endPoint = [cos(phi_L) -sin(phi_L); sin(phi_L) cos(phi_L)] * startPoint;

end