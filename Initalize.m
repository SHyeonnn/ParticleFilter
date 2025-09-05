% function [P_0] = Initalize(iter, ToA_X, ToA_Y)
%     x_0 = [0; 0];
%     sum_p_k_1 = 0;
%     sum_p_k_2 = 0;
%     p_0_sum = zeros(2);
%     for i = 1:iter
%         err_x = x_0(1, 1) - ToA_X(i, 2);
%         err_y = x_0(2, 1) - ToA_Y(i, 2);
%
%         sum_p_k_1 = sum_p_k_1 + err_x;
%         sum_p_k_2 = sum_p_k_2 + err_y;
%         sum_p_k(:, i) = [sum_p_k_1; sum_p_k_2];
%     end
%     avg_p_k_1 = sum_p_k_1/iter;
%     avg_p_k_2 = sum_p_k_2/iter;
%     err_x = 0;
%     err_y = 0;
%     for i = 1:iter
%         err_x(i) = x_0(1, 1) - ToA_X(i, 2) - avg_p_k_1;
%         err_y(i) = x_0(2, 1) - ToA_Y(i, 2) - avg_p_k_2;
%     end
%     for i = 1:iter
%         factor = [err_x(i); err_y(i)];
%         p_0_sum = p_0_sum + (factor*factor');
%     end
%     P_0 = (p_0_sum/iter);
% end

% function [P_0, p_k_avg] = Initalize(iter, ToA_X, ToA_Y)
%     x_0 = [2; 2];
%     sum_p_k_1 = 0;
%     sum_p_k_2 = 0;
%     p_k_1 = zeros(iter, 1);
%     p_k_2 = zeros(iter, 1);
%     for i = 1:iter
%         err_x(i) = x_0(1, 1) - ToA_X(i, 2);
%         p_k_2(i) = x_0(2, 1) - ToA_Y(i, 2);
%
%         sum_p_k_1 = sum_p_k_1 + p_k_1(i);
%         sum_p_k_2 = sum_p_k_2 + p_k_2(i);
%         sum_p_k(:, i) = [sum_p_k_1; sum_p_k_2];
%     end
%     avg_p_k_1 = sum_p_k_1/iter;
%     avg_p_k_2 = sum_p_k_2/iter;
%     p_k_avg = [avg_p_k_1; avg_p_k_2];
%     for i = 1:iter
%         e = [p_k_1(i) - avg_p_k_1; p_k_2(i) - avg_p_k_2];
%         eeT = e*e';
%     end
%     P_0 = mean(eeT, 3);
% end

function [P_0, p_k_avg] = Initalize(iter, ToA_X, ToA_Y)
x0 = [2; 2];    % 기본 기준점

e = zeros(2, iter);
for i = 1:iter
    e(1,i) = x0(1) - ToA_X(i, 2);
    e(2,i) = x0(2) - ToA_Y(i, 2);
end
p_k_avg = mean(e, 2);                  % 2x1
% E[ee^T] - E[e]E[e]^T
EeeT = (e * e.') / iter;               % 2x2
P_0  = EeeT - (p_k_avg * p_k_avg.');   % 2x2
end
