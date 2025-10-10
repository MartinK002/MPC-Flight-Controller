%% This funciton logs data from serial port

% === CONFIGURATION ===
port = "COM4";      % change this to your STM32's COM port
baud = 115200;      % match whatever you set in platformio monitor_speed

% === OPEN SERIAL PORT ===
s = serialport(port, baud);

% Optional: configure line terminator (STM32 sends \r\n usually)
configureTerminator(s, "LF"); % or "CR/LF" depending on CubeMX CDC settings

% === PREPARE LOG FILE ===
logfile = fopen("../../../signals/AK09916 log.txt", "w");

disp("Logging... press Ctrl+C to stop")

% === READ LOOP ===
for i=1:2e4
    line = readline(s);   % read one line from STM32
    fprintf(logfile, "%s\n", line); % save to file
    disp(line);           % show live in MATLAB console
end


% === CLEANUP ===
fclose(logfile);
clear s