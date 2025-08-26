function[all_gap_loc_Pred_5] = ToA_Pred(alpha, dt, iter, Npoints, exactPos, rangingfromAnchor1, rangingfromAnchor2, rangingfromAnchor3, rangingfromAnchor4, w_k_avg)
    H = [0 -20; 20 -20; 20 0; 20 0; 20 20; 0 20];
    err = 0;
    A = eye(2);
    Velocity = zeros(2, Npoints);
    for i=1:iter
        for j=1:Npoints
            z = [rangingfromAnchor1(i, j)^2-rangingfromAnchor2(i, j)^2-100;
                 rangingfromAnchor1(i, j)^2-rangingfromAnchor3(i, j)^2;
                 rangingfromAnchor1(i, j)^2-rangingfromAnchor4(i, j)^2+100;
                 rangingfromAnchor2(i, j)^2-rangingfromAnchor3(i, j)^2+100;
                 rangingfromAnchor2(i, j)^2-rangingfromAnchor4(i, j)^2+200;
                 rangingfromAnchor3(i, j)^2-rangingfromAnchor4(i, j)^2+100];
            estimate = pinv(H)*z; % 2 by 1
            ToA_X(i, j) = estimate(1, 1);
            ToA_Y(i, j) = estimate(2, 1);

            if j < 3
                x_k(:, j) = [ToA_X(i, j); ToA_Y(i, j)];
            else
                Pred_X(:, j) = A * [ToA_X(i, j-1); ToA_Y(i, j-1)] + Velocity(:, j-1) * dt + w_k_avg;
                x_k(:, j) = alpha * Pred_X(:, j) + (1-alpha) * [ToA_X(i, j); ToA_Y(i, j)];
                Velocity(:, j) = (Pred_X(:, j)-Pred_X(:, j-1))/dt;
            end
            err = err + sqrt((x_k(1, j)-exactPos(j, 1))^2+(x_k(2, j)-exactPos(j, 2))^2); 
        end
    end
    all_gap_loc_Pred_5 = err/(iter*Npoints);
end