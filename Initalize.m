function [P_0] = Initalize(iter, ToA_X, ToA_Y)
    x_0 = [2; 2];
    sum_p_k_1 = 0;
    sum_p_k_2 = 0;
    p_0_sum = zeros(2);
    for i = 1:iter
        err_x = x_0(1, 1) - ToA_X(i, 2);
        err_y = x_0(2, 1) - ToA_Y(i, 2);

        sum_p_k_1 = sum_p_k_1 + err_x;
        sum_p_k_2 = sum_p_k_2 + err_y;
    end
    avg_p_k_1 = sum_p_k_1/iter;
    avg_p_k_2 = sum_p_k_2/iter;
    err_x = 0;
    err_y = 0;
    for i = 1:iter
        err_x(i) = x_0(1, 1) - ToA_X(i, 2) - avg_p_k_1;
        err_y(i) = x_0(2, 1) - ToA_Y(i, 2) - avg_p_k_2;
    end
    for i = 1:iter
        factor = [err_x(i); err_y(i)];
        p_0_sum = p_0_sum + (factor*factor');
    end
    P_0 = p_0_sum/iter;
end