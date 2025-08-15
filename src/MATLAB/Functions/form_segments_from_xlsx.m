function segment = form_segments_from_xlsx(filename)
% form_segments_from_xlsx(filename, segment)    - function that takes a raw
% segment info from excel file and forms it into proper basic segments with
% basic info (start and end points and misc parameters)


% Reading table
T = readtable(filename);

T_NED2NWU = diag([1 -1 -1]);    % Transform from NED to NWU
T_NWU2NED = T_NED2NWU';         % Transform from NWU to NED

%% Storing all segments into struct (NWU)
for i = 1:size(T,1)
    segment(i).mode = string(T.mode(i));
    segment(i).startPoint = str2num(T.startPoint{i});
    segment(i).startAlt = (T.startAlt(i));
    segment(i).endPoint = str2num(T.endPoint{i});
    segment(i).endAlt = (T.endAlt(i));
    segment(i).special.centerPoint = str2num(T.center{i});
    segment(i).special.turnDir = (T.turnDir(i));
    segment(i).special.speed = (T.speed(i));
    segment(i).special.radius = str2num(T.radius{i});
    segment(i).special.numTurns = T.numTurns(i);

    % Generating start and end point of loiter orbit
    if strcmp(segment(i).mode, 'loiter')
        radVec = -segment(i).special.centerPoint + segment(i-1).startPoint;
        radVecUnit = radVec / norm(radVec, 2);
        radVec = radVecUnit * segment(i).special.radius;
        segment(i).startPoint = segment(i).special.centerPoint + radVec;

        phi_tot = 2 * pi * segment(i).special.numTurns * segment(i).special.turnDir;
        segment(i).endPoint = segment(i).special.centerPoint + [cos(phi_tot) -sin(phi_tot); sin(phi_tot) cos(phi_tot)] * radVec;
    end

end

%% Converting NWU to NED
for i = 1:length(segment)
    startPointTemp = T_NWU2NED * [segment(i).startPoint; segment(i).startAlt];
    endPointTemp = T_NWU2NED * [segment(i).endPoint; segment(i).endAlt];
    centerPointTemp = T_NWU2NED * [segment(i).special.centerPoint; segment(i).endAlt];

    segment(i).startPoint = startPointTemp(1:2);
    segment(i).startAlt = startPointTemp(3);
    segment(i).endPoint = endPointTemp(1:2);
    segment(i).endAlt = endPointTemp(3);
    segment(i).special.centerPoint = centerPointTemp(1:2);
end

end

