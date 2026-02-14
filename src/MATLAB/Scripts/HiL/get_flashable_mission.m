function [segment, waypointsNWU] = get_flashable_mission(pathToList)
%% Forming segments from xlsx file
filename = pathToList;
segment = form_segments_from_xlsx(filename);

T_NED2NWU = diag([1 -1 -1]);    % Transform from NED to NWU
T_NWU2NED = T_NED2NWU';         % Transform from NWU to NED


% Forming waypoint array for plotting
waypointsNWU = zeros(3,1);
for i = 1:length(segment)
    if strcmp(segment(i).mode, 'line')
        waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).startPoint; segment(i).startAlt]];
        waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).endPoint; segment(i).endAlt]];
    else
        waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).special.centerPoint; segment(i).startAlt]];
        waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).startPoint; segment(i).startAlt]];
        waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).endPoint; segment(i).endAlt]];
    end
end

waypointsNWU = waypointsNWU(:, 2:end);

% Processing segments (adding fillets where applicable)
segment = process_segments_w_loiter(segment);
end