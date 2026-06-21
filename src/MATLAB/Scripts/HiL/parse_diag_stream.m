function parse_diag_stream()
% PARSE_DIAG_STREAM - Continuously reads and parses diagnostic messages from COM4
% Runs until the script is manually stopped (Ctrl+C)

%% Port config
PORT     = 'COM5';
BAUD     = 115200;
SOF_BYTE = uint8(0x7E);

%% Message IDs
MSG_ID = struct(...
    'ICMDiag',  0, ...
    'BMPDiag',  1, ...
    'GPSDiag',  2, ...
    'magDiag',  3, ...
    'ICMData',  4, ...
    'BMPData',  5, ...
    'GPSData',  6, ...
    'magData',  7, ...
    'ICMStack', 8, ...
    'BMPStack', 9, ...
    'GPSStack', 10, ...
    'magStack', 11,  ...
    'GPSDebug', 12, ...
    'EKFDebug', 13, ...
    'mahDebug', 14, ...
    'navDebug', 15 ...
    );

DATA_LOG_LIST = struct(...
    'IMU', false, ...
    'BMP', false, ...
    'GPS', false, ...
    'MAG', false ...
    );
IMUDataLog = [];
BMPDataLog = [];
GPSDataLog = [];
MAGDataLog = [];

global DATA_LOGS
DATA_LOGS = struct(...
    'IMU', IMUDataLog, ...
    'BMP', BMPDataLog, ...
    'GPS', GPSDataLog, ...
    'MAG', MAGDataLog ...
    );

%% Open serial port
s = [];
while isempty(s)
    try
        s = serialport(PORT, BAUD);
        flush(s);
        fprintf('Connected to %s at %d baud. Press Ctrl+C to stop.\n', PORT, BAUD);
    catch
        fprintf('Waiting for COM connection on %s...\n', PORT);
        pause(0.5);
    end
end

%% Cleanup on exit
cleanupObj = onCleanup(@() cleanup_port(s));

%% Ring buffer
ring = uint8([]);

%% Main loop
while true
    try
        navail = s.NumBytesAvailable;
        if navail > 0
            ring = [ring; read(s, navail, 'uint8')]; %#ok<AGROW>
        end

        %% Parse all complete packets in ring buffer
        while true
            %% Need at least sof + id + len + crc = 4 bytes
            if length(ring) < 4
                break;
            end

            %% Find SOF
            sof_idx = find(ring == SOF_BYTE, 1, 'first');
            if isempty(sof_idx)
                ring = uint8([]);
                break;
            end

            %% Discard bytes before SOF
            if sof_idx > 1
                fprintf('Discarding %d bytes before SOF\n', sof_idx - 1);
                ring = ring(sof_idx:end);
            end

            %% Still need at least 4 bytes after SOF alignment
            if length(ring) < 4
                break;
            end

            %% Read length field
            msg_len = ring(3);

            %% Total packet = sof(1) + id(1) + len(1) + payload(msg_len) + crc(1)
            total = 3 + msg_len + 1;

            %% Wait until full packet available
            if length(ring) < total
                break;
            end

            %% Extract packet fields
            packet  = ring(1:total);
            msg_id  = packet(2);
            payload = packet(4:3 + msg_len);
            msg_crc = packet(total);

            %% Validate CRC over id + len + payload bytes
            crc_data     = packet(2:total - 1);
            computed_crc = checksum_u8(crc_data);

            if computed_crc ~= msg_crc
                fprintf('CRC mismatch on msg_id=%d. Discarding.\n', msg_id);
                ring = ring(2:end);
                continue;
            end

            %% Consume packet
            ring = ring(total + 1:end);

            %% Dispatch
            parse_payload(msg_id, payload, MSG_ID, DATA_LOG_LIST);
        end

        pause(0.001);

    catch err
        fprintf('Connection lost: %s\n', err.message);
        fprintf('Attempting to reconnect on %s...\n', PORT);
        try; delete(s); catch; end
        s = [];
        ring = uint8([]);

        while isempty(s)
            try
                s = serialport(PORT, BAUD);
                flush(s);
                fprintf('Reconnected to %s\n', PORT);
                cleanupObj = onCleanup(@() cleanup_port(s)); %#ok<NASGU>
            catch
                fprintf('Waiting for COM connection on %s...\n', PORT);
                pause(0.5);
            end
        end
    end
end
end


function parse_payload(msg_id, payload, MSG_ID, DATA_LOG_LIST)
global DATA_LOGS
switch msg_id

    case MSG_ID.ICMDiag
        status = payload(1);
        fprintf('[ICMDiag]  ICM init status = %d (%s)\n', status, ...
            status_str(status, 'ICM'));

    case MSG_ID.BMPDiag
        status = payload(1);
        fprintf('[BMPDiag]  BMP init status = %d (%s)\n', status, ...
            status_str(status, 'BMP'));

    case MSG_ID.magDiag
        status = payload(1);
        fprintf('[magDiag]  MAG init status = %d (%s)\n', status, ...
            status_str(status, 'MAG'));

    case MSG_ID.GPSDiag
        status = payload(1);
        fprintf('[GPSDiag]  GPS fix status = %d (%s)\n', status, ...
            status_str(status, 'GPS'));

    case MSG_ID.ICMData
        % uint32 timestamp | float[3] accel | float[3] gyro | uint32 stack
        if length(payload) < 32
            fprintf('[ICMData]  payload too short (%d bytes)\n', length(payload));
            return;
        end
        timestamp = typecast(payload(1:4),   'uint32');
        accel     = typecast(payload(5:16),  'single');
        gyro      = typecast(payload(17:28), 'single');
        stack     = typecast(payload(29:32), 'uint32');
        fprintf('[ICMData]  t=%6u ms | ax=%7.3f ay=%7.3f az=%7.3f m/s2 | gx=%7.4f gy=%7.4f gz=%7.4f rad/s | stack=%u words\n', ...
            timestamp, ...
            accel(1), accel(2), accel(3), ...
            gyro(1),  gyro(2),  gyro(3), ...
            stack);
        if(DATA_LOG_LIST.IMU)
            DATA_LOGS.IMU = [DATA_LOGS.IMU; accel(1), accel(2), accel(3), gyro(1),  gyro(2),  gyro(3)];
        end

    case MSG_ID.BMPData
        % uint32 timestamp | float pressure | uint32 stack
        if length(payload) < 12
            fprintf('[BMPData]  payload too short (%d bytes)\n', length(payload));
            return;
        end
        timestamp = typecast(payload(1:4),  'uint32');
        pressure  = typecast(payload(5:8),  'single');
        stack     = typecast(payload(9:12), 'uint32');
        fprintf('[BMPData]  t=%6u ms | pressure=%8.2f Pa | stack=%u words\n', ...
            timestamp, pressure, stack);
        if(DATA_LOG_LIST.BMP)
            DATA_LOGS.BMP = [DATA_LOGS.BMP; pressure];
        end

    case MSG_ID.magData
        % uint32 timestamp | float[3] mag | uint32 stack
        if length(payload) < 20
            fprintf('[magData]  payload too short (%d bytes)\n', length(payload));
            return;
        end
        timestamp = typecast(payload(1:4),   'uint32');
        mag       = typecast(payload(5:16),  'single');
        stack     = typecast(payload(17:20), 'uint32');
        fprintf('[magData]  t=%6u ms | mx=%7.3f my=%7.3f mz=%7.3f uT | stack=%u words\n', ...
            timestamp, ...
            mag(1), mag(2), mag(3), ...
            stack);
        if(DATA_LOG_LIST.MAG)
            DATA_LOGS.MAG = [DATA_LOGS.MAG; mag(1), mag(2), mag(3)];
        end


    case MSG_ID.GPSData
        % uint32 timestamp | float[3] posNED | float[3] velNED | float[12] cov | uint8 fix | uint32 stack
        if length(payload) < 81
            fprintf('[GPSData]  payload too short (%d bytes)\n', length(payload));
            return;
        end
        timestamp = typecast(payload(1:4),   'uint32');
        posNED    = typecast(payload(5:16),  'single');
        velNED    = typecast(payload(17:28), 'single');
        cov       = typecast(payload(29:76), 'single'); %#ok<NASGU>
        fix_type  = payload(77);
        stack     = typecast(payload(78:81), 'uint32');
        fprintf('[GPSData]  t=%6u ms | N=%7.2f E=%7.2f D=%7.2f m | vN=%5.2f vE=%5.2f vD=%5.2f m/s | fix=%d | stack=%u words\n', ...
            timestamp, ...
            posNED(1), posNED(2), posNED(3), ...
            velNED(1), velNED(2), velNED(3), ...
            fix_type, stack);

    case MSG_ID.GPSDebug
        if length(payload) == 1
            fprintf('[GPSDebug] marker = 0x%02X\n', payload(1));
        elseif length(payload) >= 6
            bytes_rx = uint16(payload(5)) + uint16(payload(6)) * 256;
            fprintf('[GPSDebug] dma_result=%d | dma_state=%d | dma_error=%d | dma_lock=%d | bytes_rx=%d\n', ...
                payload(1), payload(2), payload(3), payload(4), bytes_rx);
        end

    case MSG_ID.EKFDebug
        if length(payload) < 88
            fprintf('[EKFDebug] payload too short (%d bytes)\n', length(payload));
            return;
        end

        try
            timestamp = typecast(payload(1:4),   'uint32');
            posNED    = typecast(payload(5:16),  'single');
            velNED    = typecast(payload(17:28), 'single');
            quat      = typecast(payload(29:44), 'single');
            biasA     = typecast(payload(45:56), 'single');
            biasG     = typecast(payload(57:68), 'single');
            biasM     = typecast(payload(69:80), 'single');
            biasB     = typecast(payload(81:84), 'single');
            stack     = typecast(payload(85:88), 'uint32');
        catch e
            fprintf('[EKFDebug] parse error: %s\n', e.message);
            return;
        end

        eulerAngles = rad2deg(single(quat2eul(double(quat))));
        fprintf(['[EKFDebug] t=%6u ms | N= %7.2f E= %7.2f D= %7.2f m | vN= %5.2f vE= %5.2f vD= %5.2f m/s |\n' ...
            ], ...
            timestamp, posNED(1), posNED(2), posNED(3), ...
            velNED(1), velNED(2), velNED(3));
        % fprintf(['[EKFDebug] t=%6u ms |' ...
        %     ' yaw=%7.2f pitch=%7.2f roll=%7.2f deg\n' ...
        %     ' bax=%7.2f bay=%7.2f baz=%7.2f m/s2 | bgx=%7.2f bgy=%7.2f bgz=%7.2f rad/s |\n' ...
        %     ' bmx=%7.2f bmy=%7.2f bmz=%7.2f | bb=%7.2f | stack=%u words\n'], ...
        %     timestamp,...
        %     eulerAngles(1), eulerAngles(2), eulerAngles(3), ...
        %     biasA(1), biasA(2), biasA(3), ...
        %     biasG(1), biasG(2), biasG(3), ...
        %     biasM(1), biasM(2), biasM(3), ...
        %     biasB, stack);

        case MSG_ID.mahDebug
        if length(payload) < 24
            fprintf('[mahDebug]  payload too short (%d bytes)\n', length(payload));
            return;
        end
            timestamp = typecast(payload(1:4),   'uint32');
            q = typecast(payload(5:20),  'single');
            stack = typecast(payload(21:24),  'uint32');

            eulerAngles = rad2deg(quat2eul(q));

             fprintf(['[mahDebug] t=%6u ms | yaw=%7.2f pitch=%7.2f roll=%7.2f deg\n | stack = %u words \n' ...
            ], ...
            timestamp, eulerAngles(1), eulerAngles(2), eulerAngles(3), ...
            stack);

        case MSG_ID.navDebug
        if length(payload) < 32
            fprintf('[navDebug]  payload too short (%d bytes)\n', length(payload));
            return;
        end
            timestamp = typecast(payload(1:4),   'uint32');
            posNED= typecast(payload(5:16),  'single');
            velNED= typecast(payload(17:28),  'single');
            stack = typecast(payload(29:32),  'uint32');


             fprintf(['[navDebug] t=%6u ms |  N= %7.2f  E= %7.2f  D= %7.2f m\n' , ...
                      '                    | vN= %7.2f vE= %7.2f vD= %7.2f m/s\n' , ...
                      '                    | stack = %u words \n' ...
            ], ...
            timestamp, posNED(1), posNED(2), posNED(3), ...
            velNED(1), velNED(2), velNED(3), stack);

end


end


function cs = checksum_u8(data)
cs = uint8(mod(sum(uint16(data)), 256));
end


function s = status_str(val, kind)
switch kind
    case 'ICM'
        if val == 0; s = 'ICM_OK'; else; s = 'ICM_NOT_OK'; end
    case 'BMP'
        if val == 0; s = 'BMP_OK'; else; s = 'BMP_NOT_OK'; end
    case 'MAG'
        if val == 0; s = 'MAG_OK'; else; s = 'MAG_NOT_OK'; end
    case 'GPS'
        switch val
            case 0;    s = 'GPS_3D_SOL';
            case 1;    s = 'GPS_2D_SOL';
            case 2;    s = 'GPS_NO_FIX';
            otherwise; s = 'UNKNOWN';
        end
    otherwise
        s = 'UNKNOWN';
end
end


function cleanup_port(s)
try; delete(s); catch; end
end