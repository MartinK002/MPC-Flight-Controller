function H = ESEKF_meas_jacobian(x_hat0,enum)
%EKF_MEAS_JACOBIAN Summary of this function goes here
%   Detailed explanation goes here

switch enum
    case EKFSensorCall.GPS
        H = h_ESEKFgpsJacobian(x_hat0);
    case EKFSensorCall.BAROMETER
        H = h_ESEKFbaroJacobian(x_hat0);
    case EKFSensorCall.PITOT
        H = h_ESEKFpitotJacobian(x_hat0);
    case EKFSensorCall.MAGNETOMETER
        H = h_ESEKFmagJacobian(x_hat0);

end

