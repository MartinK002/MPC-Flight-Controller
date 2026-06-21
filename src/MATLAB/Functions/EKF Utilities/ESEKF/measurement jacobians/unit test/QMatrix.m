clc
clear all
close all

varVec_pos = zeros(3,1);    % δp process noise
varVec_vel = [0.0047; 0.0043; 0.0040]; % δv process noise = var(accelerometer)
varVec_quat = [0.563160408241672e-4; 0.768267587630432e-4; 0.947113444800123e-4]; % δθ process noise = var(gyroscope)
varVec_ba = [1e-3; 1e-3; 1e-3]; % δb_a process noise = var(b_a)
varVec_bg = [1e-3; 1e-3; 1e-3]; % δb_g process noise = var(b_g)
varVec_bm = [1e-3; 1e-3; 1e-3]; % unknown but copied from ba
varVec_b = 1e-3;

cell = {varVec_pos, varVec_vel, varVec_quat, varVec_ba, varVec_bg, varVec_bm, varVec_b};

dt = 1/100;
Qd = single(ESEKF_get_discrete_variance_final(cell, dt));

[r,c] = size(Qd)

idx = 1;
for(i = 1:r)

    for(j = i:c)

        if(Qd(i,j) > 0)

            if(Qd(i,j) < 1e-7)
                QdArray(idx) = 1e-7;
            else
                QdArray(idx) = Qd(i,j);
            end
            QdRowIdx(idx) = i;
            QdColIdx(idx) = j;
            idx = idx + 1;
        end

    end

end

QdArray = QdArray.';



Qd = single(ESEKF_get_discrete_variance_final(cell, dt));

Qd12 = chol(Qd, 'upper');
[r, c] = size(Qd12);
idx = 1;
eps = 1e-6;
for(i = 1:r)

    for(j = 1:c)

        if(abs(Qd12(i,j)) > 0)

            if(abs(Qd12(i,j)) < eps)
                elSign = sign(Qd12(i,j));
                Qd12Array(idx) = eps * elSign;
            else
                Qd12Array(idx) = Qd12(i,j);
            end
            Qd12RowIdx(idx) = i - 1;
            Qd12ColIdx(idx) = j - 1;
            idx = idx + 1;
        end

    end

end
Qd12Array = Qd12Array.';