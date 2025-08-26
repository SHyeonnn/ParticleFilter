function[all_gap_loc_toa_5, ToA_X, ToA_Y] = ToA_Alg(iter, Npoints, exactPos, rangingfromAnchor1, rangingfromAnchor2, rangingfromAnchor3, rangingfromAnchor4)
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
            ToA_X(i, j) = estimate(1, 1);
            ToA_Y(i, j) = estimate(2, 1);

            err = err + sqrt((ToA_X(i, j)-exactPos(j, 1))^2+(ToA_Y(i, j)-exactPos(j, 2))^2);
        end
    end
    all_gap_loc_toa_5 = err/(iter*Npoints);
end