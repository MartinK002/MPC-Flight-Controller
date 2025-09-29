% data: vector of raw biasable samples (stationary), already scaled to SI and with DC offsets removed if needed
% e.g. for gyro Y: raw = data(:,5); Ts = 0.005;

function [var_eta, Qc, Qb, eta] = estimate_bias_rw(raw, Ts)
    % inputs:
    %   raw - Nx1 vector (stationary sensor channel, units e.g. rad/s or m/s^2)
    %   Ts  - sample period (s)
    %
    % outputs:
    %   var_eta - variance of eta estimates (units^2 / s^2)
    %   Qc      - continuous-time PSD (units^2 / s)
    %   Qb      - discrete increment variance (units^2) suitable for b_{k+1}=b_k + w_b with Var(w_b)=Qb
    %   eta     - vector of diff(b_smooth)/Ts values

    N = length(raw);
    if N < 10, error('need more samples'); end

    % 1) remove mean (bias) to isolate low-frequency drift
    raw = raw - mean(raw);

    % 2) smooth to remove measurement noise; choose window several seconds
    fs = 1/Ts;
    M_sec = 5.0;              % smoothing window in seconds, tune (2s is a reasonable start)
    M = max(3, round(M_sec*fs)); 
    b_est = movmean(raw, M, 'Endpoints','shrink');  
    % Alternative zero-phase:
    % b_est = filtfilt(ones(M,1)/M, 1, raw);

    % 3) compute eta estimates
    eta = diff(b_est) / Ts;   % length N-1

    % optionally discard first/last few samples if you used filtfilt/movmean boundary
    eta = eta(~isnan(eta));

    % 4) stats
    var_eta = var(eta, 1);    % population var preferred (1)
    Qc = var_eta * Ts;        % continuous PSD (units^2 / s)
    Qb = var_eta * Ts^2;      % discrete var of b increment

    % return
end