function [all_gap_loc_KF_diagK, Trace_P] = KF_diagK(dt, iter, Npoints, exactPos, rangingfromAnchor1, rangingfromAnchor2, rangingfromAnchor3, rangingfromAnchor4, ToA_X, ToA_Y, Q, w_k_avg, NoiseVar)
    H = [0 -20; 20 -20; 20 0; 20 0; 20 20; 0 20];
    A = eye(2);    
    err = 0;
    for i = 1:iter
        P = Initalize(iter, ToA_X, ToA_Y); % x_0_hat, P_0로 초기화
        trace_P(i, 1) = trace(P);
        x_k = zeros(2, Npoints);
        for j = 1:Npoints
            z_k = [rangingfromAnchor1(i, j)^2-rangingfromAnchor2(i, j)^2-100;
                  rangingfromAnchor1(i, j)^2-rangingfromAnchor3(i, j)^2;
                  rangingfromAnchor1(i, j)^2-rangingfromAnchor4(i, j)^2+100;
                  rangingfromAnchor2(i, j)^2-rangingfromAnchor3(i, j)^2+100;
                  rangingfromAnchor2(i, j)^2-rangingfromAnchor4(i, j)^2+200;
                  rangingfromAnchor3(i, j)^2-rangingfromAnchor4(i, j)^2+100];
            if j < 3
                x_k(:, j) = [ToA_X(i, j); ToA_Y(i, j)]; % 계산 속도를 위해 인수로 받아온 ToA 값을 바로 사용함
            else
                % 1. Prediction Step
                Pred_x_k = A * x_k(:, j-1) + (Velocity(:, j-1) * dt) + w_k_avg;
                Pred_P_k = A*P*A' + Q;
                % 2. Kalman Gain Calculation Step
                R = R_Matrix(i, j, rangingfromAnchor1, rangingfromAnchor2, rangingfromAnchor3, rangingfromAnchor4, NoiseVar);
                K_k_factor = H*Pred_P_k*H' + R;
                diag_K_k = Pred_P_k * H' * pinv([K_k_factor(1, 1) 0 0 0 0 0; ...
                                                 0 K_k_factor(2, 2) 0 0 0 0; ...
                                                 0 0 K_k_factor(3, 3) 0 0 0; ...
                                                 0 0 0 K_k_factor(4, 4) 0 0; ...
                                                 0 0 0 0 K_k_factor(5, 5) 0; ...
                                                 0 0 0 0 0 K_k_factor(6, 6)]);
                % 3. Estimation Step
                x_k(:, j) = Pred_x_k + diag_K_k*(z_k - H*Pred_x_k);
                P = Pred_P_k - diag_K_k*H*Pred_P_k;
                trace_P(i, j-1) = trace(P);
            end
            if j > 1
                Velocity(:, j) = (x_k(:, j)-x_k(:, j-1))/dt;
            end
            err = err + sqrt((x_k(1, j)-exactPos(j, 1))^2+(x_k(2, j)-exactPos(j, 2))^2);
        end
    end
    Trace_P = mean(trace_P);
    all_gap_loc_KF_diagK = err/(iter*Npoints);
end