function generate_mission(segments)

fid = fopen('..\..\..\C\lib\mission\mission.c', "w");
fprintf(fid, '#include "mission.h"\n');
fprintf(fid, '\n');

fprintf(fid, "static const wp_segment missionSegments[] = \n");
fprintf(fid, "{\n\n");


for i = 1:length(segments)

    fprintf(fid, ['// Segment number: ', num2str(i), '\n']);
    fprintf(fid, "{\n");

    fprintf(fid, '.startPoint = {%s, %s},\n', ...
        cfloat(segments(i).startPoint(1)), ...
        cfloat(segments(i).startPoint(2)));

    fprintf(fid, '.startAlt = %s,\n', ...
        cfloat(segments(i).startAlt));

    fprintf(fid, '.endPoint = {%s, %s},\n', ...
        cfloat(segments(i).endPoint(1)), ...
        cfloat(segments(i).endPoint(2)));

    fprintf(fid, '.endAlt = %s,\n', ...
        cfloat(segments(i).endAlt));

    fprintf(fid, '.threshold = %s,\n', cfloat(10.0));

    fprintf(fid, '.centerPoint = {%s, %s},\n', ...
        cfloat(segments(i).special.centerPoint(1)), ...
        cfloat(segments(i).special.centerPoint(2)));

    fprintf(fid, '.loitDir = %d,\n', ...
        int8(segments(i).special.turnDir));

    fprintf(fid, '.desiredVel = %s,\n', ...
        cfloat(segments(i).special.speed));

    fprintf(fid, '.radius = %s,\n', ...
        cfloat(segments(i).special.radius));

    fprintf(fid, '.numTurns = %s,\n', ...
        cfloat(segments(i).special.numTurns));

    if strcmp(segments(i).mode, 'line')
        fprintf(fid, '.mode = L1_LINE,\n');
    elseif strcmp(segments(i).mode, 'arcTransition')
        fprintf(fid, '.mode = L1_ARC_TRANSITION,\n');
    else
        fprintf(fid, '.mode = L1_LOITER,\n');
    end

    fprintf(fid, "},\n\n");

end

fprintf(fid, "};\n");

fprintf(fid, "static const mission_t mission = \n{\n");
fprintf(fid, ".segments = missionSegments, \n");
fprintf(fid, ".numSegments = sizeof(missionSegments) / sizeof(missionSegments[0]), \n");
fprintf(fid, "};\n\n");

fprintf(fid, "const mission_t *get_mission(void)\n");
fprintf(fid, "{\n");
fprintf(fid, "return &mission;\n}");

fclose(fid);

end

function str = cfloat(x)

    if isinf(x)
        str = "1e6f";   % your infinity substitute
        return
    end

    x = single(x);

    % Check if integer-valued
    if abs(x - round(x)) < eps(single(1))
        str = sprintf('%.0f.0f', x);   % force 10.0f
    else
        str = sprintf('%.9g', x);

        % If scientific notation without decimal point, ensure it's float-valid
        if contains(str, 'e') && ~contains(str, '.')
            str = strrep(str, 'e', '.0e');
        end

        str = strcat(str, 'f');
    end
end
