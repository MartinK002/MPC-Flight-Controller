clc
clear all

%% Hardware-in-the-loop guidance test environment
% HiL test nr.1 (HiL-1)
% Goal: validate C implementation of guidance and control system of the
% autopilot
%
% Methodology: 
% - EKF_L1_guidance() and EKF_Cascade_controller() run on MCU
% - MATLAB supplies EKF estimates to MCU from sim environment
% - control generated in MCU is injected into flight dynamics simulation

%% Sim and animation parameters
simstep = 1e-3; % simulation step [s]
animstep = 200; % animation step

Tspan = 100; % simulation time end
Td = 1/50;  % discretization time
T_NED2NWU = diag([1 -1 -1]);    % Transform from NED to NWU
T_NWU2NED = T_NED2NWU';         % Transform from NWU to NED

segmentSelect = 1;             % initializing segmentSelect
threshold = 5;                % initializing segment endpoint detection threshold [m]
%% Forming segments from xlsx file
 filename = 'waypoints.xlsx';
% segment = form_segments_from_xlsx(filename);
% 
% 
% % Forming waypoint array for plotting
% waypointsNWU = zeros(3,1);
% for i = 1:length(segment)
%     if strcmp(segment(i).mode, 'line')
%         waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).startPoint; segment(i).startAlt]];
%         waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).endPoint; segment(i).endAlt]];
%     else
%         waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).special.centerPoint; segment(i).startAlt]];
%         waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).startPoint; segment(i).startAlt]];
%         waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).endPoint; segment(i).endAlt]];
%     end
% end
% 
% waypointsNWU = waypointsNWU(:, 2:end);
% 
% % Processing segments (adding fillets where applicable)
% segment = process_segments_w_loiter(segment);
% 
[segment, waypointsNWU] = get_flashable_mission(filename);

%% Initial conditions
% set to trim conditions
delta_l = 0;
delta_m = -0.0945;
delta_n = 0;
delta_T = 0.3388;
dT_start = delta_T;

x0 = [10 30 -10 9.1019 0 1.1921 0 0 0 0 0.1302 0 delta_l delta_m delta_n delta_T]'; % initial conditions (trim)
u0 = [delta_l delta_m delta_n delta_T]'; % initial control input

n = length(x0);
m = length(u0);

%% Setting various initial values before sim

u = u0;
x = x0;

%% Simming with RK4
x_sampled = x0;
control_timer = 0;
EKF_timer = 0;
dt = simstep;
t_sim = zeros(Tspan/simstep + 1, 1);    % initializing sim time vector
t_current = 0;                          % initial time
%X_out = zeros(n, length(t_sim));       % init output state vector for all steps
%U_out = zeros(m, length(t_sim));        % init control state vector for all steps
%Xdot_out = zeros(n, length(t_sim));
P_goal_out = zeros(3, length(t_sim));   % same thing but for p_goal
p_goal = zeros(3,1);
PID_debug = zeros(7, 1);
% PID_debug_out = zeros(7, length(t_sim));
debugout = zeros(7, 1);

wind = 0*ones(2,1);

% Setting up EKF
EKF_Setup;

%% Init comms with MCU
% Message format: [
port = "COM4"; 
baud = 115200;
seq = 0;
f_MCU = 20;

s = serialport(port, baud);
%configureTerminator(s, "LF");

% Establish handshake
fprintf("Trying to establish handshake... \n");
while true
    % while(s.NumBytesAvailable < 5)
    %     pause(0.001);
    % end
    line = read(s, 5, 'uint8')
    if(isequal(line, uint8('READY')))
        fprintf("HANDSHAKE ESTABLISHED! \n")
        break;
    end
end
writeline(s, "START");
flush(s);

% Going from t0 to Tspan
for i = 1:length(t_sim)+1

    t_sim(i) = t_current;   % storing sim time for plotting
    control_timer = control_timer + simstep;  % storing time to determine when to sample
    EKF_timer = EKF_timer + simstep;

    % Integrating with RK4
    k1 = RC_MODEL(u, x, wind);
    k2 = RC_MODEL(u, x + 0.5*dt*k1, wind);
    k3 = RC_MODEL(u, x + 0.5*dt*k2, wind);
    k4 = RC_MODEL(u, x + dt*k3, wind);
    x = x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
    x_sampled = x;  % recording sample in case its time to do generate control
    wind_sim = wind;

    % Simming IMU bias
    [b_asim, b_gsim] = biasDynamics([b_a0; b_g0], simstep);
    b_a0 = b_asim;
    b_g0 = b_gsim;

    if(EKF_timer >= EKF_dt)
        [x_hat, P_new, omega_out] = ESEKF_wrapper(x_hat0, x_sampled, k1, wind_sim, P_prev, Qc_struct, R_struct, deltaTime, b_a0, b_g0);
        EKF_timer = 0;
        x_hat0 = x_hat;
        P_prev = P_new;
        X_hat_out(:, i) = x_hat0;

        
    end

    if(control_timer >= 1/f_MCU)

        % Send EKF
        isValidPacketReceived = false;
        attemptCntr = 0;
        fprintf(['-> t_sim = ', num2str(t_current), 's, attempting u_rx...\n']);
        while(~isValidPacketReceived)
            HIL_send_EKF_estimates(s, [x_hat; omega_out], seq);
            pause(0.010);

            % Block until reply
            [u_rx, isValid] = HIL_recieve_command(s, seq);
            attemptCntr = attemptCntr + 1;

            if isValid
                u = u_rx;
                seq = seq + 1;
                if(seq >= 256)
                    seq = 0;
                end
                control_timer = 0;
                isValidPacketReceived = true;
                fprintf(['   Success after ', num2str(attemptCntr), ' attempts! \n']);
                
            end
            if attemptCntr >= 100
                seq
                error('u_rx timeout.')
            end
        end
    end




    X_out(:,i) = x; % storing states for plotting
    U_out(:,i) = u; % storing outputs for plotting

    t_current = t_current + simstep;    % updating current sim time
    if(t_current >= 76)
        flush(s);
        break;
    end
    % if mod(i,1000)==0
    %     fprintf("Time: %.2f\n", t_current);
    % end

end