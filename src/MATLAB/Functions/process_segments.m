function processedSegments = process_segments(segment)
%PROCESS_SEGMENTS Function to handle processing raw segment data into
%                 version usable for smooth guidance
%   Detailed explanation goes here

% TODO: add handling of loiter points
%       add skipping fillets if theta is too small and handle line segment
%       updates accordingly
%       treat edge case where theta is near zero

FILLET_ANGLE_MAX_THRESH = deg2rad(170);
FILLET_ANGLE_MIN_THRESH = deg2rad(30);
R_max = 20;

numPoints = length(segment) + 1;
numInnerPoints = numPoints - 2;
numSegments = length(segment) + numInnerPoints;     % need current number of segments + number of fillets
numFillets = 0;

radEval = @(x) -4*R_max/(pi)^2 * (x - pi/2)^2 + R_max;
arcSegments = struct([]);
processedSegments = cell2struct(cell(size(fieldnames(segment))), fieldnames(segment), 1);
isArc = [false];
filletIndices = [];  % index after which a fillet is inserted
% Generating fillet segments
for i = 1:numInnerPoints
    P1 = segment(i).startPoint;
    P2 = segment(i).endPoint;
    P3 = segment(i+1).endPoint;

    p21 = P2 - P1;
    v1 = p21 / norm(p21,2);

    p32 = P3 - P2;
    v2 = p32 / norm(p32, 2);

    theta = acos(dot(v1,-v2)); % (-) on v2 to get inner angle, not outer! Otherwise we would have to do pi - theta;

    % only fillet if segments aren't close to colinear
    if (abs(theta) < FILLET_ANGLE_MAX_THRESH && abs(theta) > FILLET_ANGLE_MIN_THRESH)
        
        R = radEval(abs(theta));    % adapting turn radius to angle between segments
        d = abs(R / tan(theta/2));  % distance from point we're filleting to tangent points
    
        % getting tangent point vectors
        T1 = P2 - d*v1;
        T2 = P2 + d*v2;
    
        % getting center of arc
        b = (v2 - v1) / norm(v2 - v1, 2);   % bisector unit vector
        C = P2 + R * b / sin(theta/2);      % center point of arc
    
        % calculating turn direction in transition arc
        turnDirection = sign(v1(1)*v2(2) - v1(2)*v2(1));
        
        arcSegments(i).mode = 'arcTransition';
        arcSegments(i).startPoint = T1;
        arcSegments(i).startAlt = norm(T1 - P1)/norm(p21) * (segment(i).endAlt - segment(i).startAlt) + segment(i).startAlt;
        arcSegments(i).endPoint = T2;
        arcSegments(i).endAlt = norm(T2 - P2)/norm(p32) * (segment(i+1).endAlt - segment(i+1).startAlt) + segment(i+1).startAlt;
        arcSegments(i).special.centerPoint = C;
        arcSegments(i).special.turnDir = turnDirection;
        arcSegments(i).special.speed = segment(i).special.speed;    % inherit speed from previous segment
        arcSegments(i).special.radius = R;

        filletIndices(end+1) = i;  % means fillet between segment(i) and segment(i+1)
        numFillets = numFillets + 1;
        isArc(end+1) = true;
    else
        isArc(end+1) = false;
    end

end
isArc(end+1) = false;
numSegments = length(segment) + numFillets;

% Forming final struct of processed segments
arcIdx = 1;

for i = 1:length(segment)
    seg = segment(i);

    % Always assign start and end from original unless arc present
    seg.startPoint = segment(i).startPoint;
    seg.endPoint = segment(i).endPoint;
    seg.startAlt = segment(i).startAlt;
    seg.endAlt = segment(i).endAlt;

    % Overwrite start point and altitude if arc precedes
    if i > 1 && isArc(i)
        seg.startPoint = arcSegments(arcIdx - 1).endPoint;
        seg.startAlt = arcSegments(arcIdx - 1).endAlt;
    end

    % Overwrite end point and altitude if arc follows
    if i < length(isArc) && isArc(i+1)
        seg.endPoint = arcSegments(arcIdx).startPoint;
        seg.endAlt = arcSegments(arcIdx).startAlt;
    end

    processedSegments(end+1) = seg;

    % Insert arc after segment if needed
    if i < length(segment) && isArc(i+1)
        processedSegments(end+1) = arcSegments(arcIdx);
        arcIdx = arcIdx + 1;
    end
end

processedSegments = processedSegments(2:end);

for i = 1:length(segment)
    if (strcmp(segment(i).mode, 'line') && i < length(segment))
        if (strcmp(segment(i+1).mode, 'arcTransition') || strcmp(segment(i+1).mode, 'loiter'))
            segment(i).endPoint = segment(i+1).startPoint;
            segment(i).endAlt = segment(i+1).startAlt;
        end
        if (i>1 && (strcmp(segment(i-1).mode, 'arcTransition')))
            segment(i).startPoint = segment(i-1).endPoint;
            segment(i).startAlt = segment(i-1).endAlt;
        end

    end
end
end

