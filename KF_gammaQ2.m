function [all_gap_loc_KF] = KF_gammaQ2(dt, gamma, iter, Npoints, exactPos, rangingfromAnchor1, rangingfromAnchor2, rangingfromAnchor3, rangingfromAnchor4, ToA_X, ToA_Y, Q, w_k_avg, NoiseVar)
    P = Initalize(iter, ToA_X, ToA_Y); % x_0_hat, P_0로 초기화
    H = [0 -20; 20 -20; 20 0; 20 0; 20 20; 0 20];
    A = eye(2);    
    err = 0;
    gamma_Q = Q;
    for i = 1:iter
        for j = 1:Npoints
            z_k = [rangingfromAnchor1(i, j)^2-rangingfromAnchor2(i, j)^2-100;
                  rangingfromAnchor1(i, j)^2-rangingfromAnchor3(i, j)^2;
                  rangingfromAnchor1(i, j)^2-rangingfromAnchor4(i, j)^2+100;
                  rangingfromAnchor2(i, j)^2-rangingfromAnchor3(i, j)^2+100;
                  rangingfromAnchor2(i, j)^2-rangingfromAnchor4(i, j)^2+200;
                  rangingfromAnchor3(i, j)^2-rangingfromAnchor4(i, j)^2+100];
            % 1. Prediction Step
            if j < 3
                ToAPos = pinv(H)*z_k;
                estimatedPos(:, j) = ToAPos;
            else
                Velocity = [(estimatedPos(1, j-1) - estimatedPos(1, j-2))/dt;
                            (estimatedPos(2, j-1) - estimatedPos(2, j-2))/dt];
                Pred_x_k = A * estimatedPos(:, j-1) + (Velocity * dt) + w_k_avg;
                Q = gamma_Q * exp(-1*gamma*(j-3));
                P_k = A*P*A' + Q;
                % 2. Kalman Gain Calculation Step
                R = R_Matrix(i, j, rangingfromAnchor1, rangingfromAnchor2, rangingfromAnchor3, rangingfromAnchor4, NoiseVar);
                K_k = P_k * H' * pinv(H*P_k*H'+R);
                % 3. Estimation Step
                estimatedPos(:, j) = Pred_x_k + K_k*(z_k - H*Pred_x_k);
                P = P_k - K_k*H*P_k;
            end
            err = err + sqrt((estimatedPos(1, j)-exactPos(j, 1))^2+(estimatedPos(2, j)-exactPos(j, 2))^2);
        end
    end
    all_gap_loc_KF = err/(iter*Npoints);
end