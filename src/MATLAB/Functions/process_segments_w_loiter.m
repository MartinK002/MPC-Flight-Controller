function processedSegments = process_segments_w_loiter(segment)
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
%% Generating fillet segments
i = 1;
transIdx = 0;
while i < length(segment)
    % if next segment is loiter
    if strcmp(segment(i+1).mode, 'loiter')
        i = i + 2;  % skip to segment after that which will be line
        if i >= length(segment)     % break if out of bounds
            break;
        end
        % if not, fillet two neighboring segments
    else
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
            transIdx = transIdx + 1;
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

            arcSegments(transIdx).mode = 'arcTransition';
            arcSegments(transIdx).startPoint = T1;
            arcSegments(transIdx).startAlt = norm(T1 - P1)/norm(p21) * (segment(i).endAlt - segment(i).startAlt) + segment(i).startAlt;
            arcSegments(transIdx).endPoint = T2;
            arcSegments(transIdx).endAlt = norm(T2 - P2)/norm(p32) * (segment(i+1).endAlt - segment(i+1).startAlt) + segment(i+1).startAlt;
            arcSegments(transIdx).special.centerPoint = C;
            arcSegments(transIdx).special.turnDir = turnDirection;
            arcSegments(transIdx).special.speed = segment(i).special.speed;    % inherit speed from previous segment
            arcSegments(transIdx).special.radius = R;
            arcSegments(transIdx).special.numTurns = 0;    % irrelevant

            filletIndices(end+1) = i;  % means fillet between segment(i) and segment(i+1)
            numFillets = numFillets + 1;
            isArc(end+1) = true;
        else
            isArc(end+1) = false;
        end
        i = i + 1;
    end
end
isArc(end+1) = false;
numSegments = length(segment) + numFillets;

% Forming final struct of processed segments
arcIdx = 1;
processedSegments = cell2struct(cell(size(fieldnames(segment))), fieldnames(segment), 1);
procIdx = 1;
for i = 1:length(segment)
    seg = segment(i);
    processedSegments(end+1) = seg;

    if arcIdx <= length(arcSegments)
        if i == filletIndices(arcIdx)
            processedSegments(end + 1) = arcSegments(arcIdx);
            arcIdx = arcIdx + 1;
            procIdx = procIdx + 2;
        else
            procIdx = procIdx + 1;
        end
    end
end
processedSegments = processedSegments(2:end);

for i = 1:length(processedSegments)
    if strcmp(processedSegments(i).mode, 'line')
        
        % Rule 1 + Rule 2: adjust endPoint if next segment is arcTransition or loiter
        if i < length(processedSegments)
            if strcmp(processedSegments(i+1).mode, 'arcTransition') || strcmp(processedSegments(i+1).mode, 'loiter')
                processedSegments(i).endPoint = processedSegments(i+1).startPoint;
                processedSegments(i).endAlt = processedSegments(i+1).startAlt;
            end
        end
        
        % Rule 3: adjust startPoint if previous segment is arcTransition
        if i > 1
            if strcmp(processedSegments(i-1).mode, 'arcTransition')
                processedSegments(i).startPoint = processedSegments(i-1).endPoint;
                processedSegments(i).startAlt = processedSegments(i-1).endAlt;
            end
        end
    end
end
end

