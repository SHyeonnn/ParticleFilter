function[all_gap_loc_lpf_5] = ToA_LPF(alpha, iter, Npoints, exactPos, rangingfromAnchor1, rangingfromAnchor2, rangingfromAnchor3, rangingfromAnchor4)
    H = [0 -20; 20 -20; 20 0; 20 0; 20 20; 0 20];
    err = 0;

    for i=1:iter
        for j=1:Npoints
            z = [rangingfromAnchor1(i, j)^2-rangingfromAnchor2(i, j)^2-100;
                 rangingfromAnchor1(i, j)^2-rangingfromAnchor3(i, j)^2;
                 rangingfromAnchor1(i, j)^2-rangingfromAnchor4(i, j)^2+100;
                 rangingfromAnchor2(i, j)^2-rangingfromAnchor3(i, j)^2+100;
                 rangingfromAnchor2(i, j)^2-rangingfromAnchor4(i, j)^2+200;
                 rangingfromAnchor3(i, j)^2-rangingfromAnchor4(i, j)^2+100];
            estimate = pinv(H)*z; % 2 by 1
            % if j < 3 % 성능이 안 좋음
            if j < 5
                estimate_x_lpf(i, j) = estimate(1, 1); % ToA 값 사용
                estimate_y_lpf(i, j) = estimate(2, 1);
            else
                estimate_x_lpf(i, j) = alpha * estimate_x_lpf(i, j-1) + (1-alpha) * estimate(1, 1);
                estimate_y_lpf(i, j) = alpha * estimate_y_lpf(i, j-1) + (1-alpha) * estimate(2, 1);
            end
            err = err + sqrt((exactPos(j, 1)-estimate_x_lpf(i, j))^2+(exactPos(j, 2)-estimate_y_lpf(i, j))^2);
        end
    end
    all_gap_loc_lpf_5 = err/(iter*Npoints);
end