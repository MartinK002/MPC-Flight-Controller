function H = IESEKF_meas_jacobian(x_hat0,enum)
%EKF_MEAS_JACOBIAN Summary of this function goes here
%   Detailed explanation goes here

switch enum
    case EKFSensorCall.GPS
        H = h_IESEKFgpsJacobian(x_hat0);
    case EKFSensorCall.BAROMETER
        H = h_IESEKFbaroJacobian(x_hat0);
    case EKFSensorCall.PITOT
        H = h_IESEKFpitotJacobian(x_hat0);
    case EKFSensorCall.MAGNETOMETER
        H = h_IESEKFmagJacobian(x_hat0);

end

