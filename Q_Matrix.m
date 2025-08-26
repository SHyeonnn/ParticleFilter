% function [Q, w_k_avg] = Q_Matrix(dt, exactPos, iter, ToA_X, ToA_Y)
%     sum_w_k_1 = 0;
%     sum_w_k_2 = 0;
%     Q_sum = zeros(2);
%     A = eye(2);
%     for i=1:iter
%         for j=1:2
%             x_k(:, 2) = [ToA_X(i, j); ToA_Y(i, j)]; % (1, 1), (2, 2)에서 ToA 값 호출
%         end
%         Velocity = (x_k(:, 2) - x_k(:, 1))./dt;
%         x_k_pre = [ToA_X(i, 2); ToA_Y(i, 2)] + Velocity.*dt; 
%         % x axis
%         w_k_1(i) = (exactPos(3, 1) - x_k_pre(1));
%         % y axis
%         w_k_2(i) = (exactPos(3, 2) - x_k_pre(2));
% 
%         sum_w_k_1 = sum_w_k_1 + w_k_1(i);
%         sum_w_k_2 = sum_w_k_2 + w_k_2(i);
%     end
%     w_k_1_avg = sum_w_k_1/iter;
%     w_k_2_avg = sum_w_k_2/iter;
%     w_k_avg = [w_k_1_avg; w_k_2_avg];
% 
%     for i = 1:iter
%         for j = 1:2
%             x_k(:,j) = [ToA_X(i, j); ToA_Y(i, j)];
%         end
%         Velocity = (x_k(:, 2) - x_k(:, 1))/dt;
%         x_k_pre = [ToA_X(i, 2); ToA_Y(i, 2)] + Velocity*dt + w_k_avg;
%         % X축 값
%         w_k_1(i) = (exactPos(3, 1) - x_k_pre(1));
%         % Y축 값
%         w_k_2(i) = (exactPos(3, 2) - x_k_pre(2));
%     end
%     for k = 1:iter
%         factor = [w_k_1(k); w_k_2(k)];
%         Q_sum = Q_sum + factor*factor';
%     end
%     Q = Q_sum/iter;
% end

function [Q_matrix,w_avg] = Q_Matrix(dt, exactPos, iter, ToA_X, ToA_Y)
Q = zeros(2,2);
A = [1 0; 0 1];
w = zeros(2,1);

for i = 1:iter
    Pos_1 = [ToA_X(i,1); ToA_Y(i,1)];
    Pos_2 = [ToA_X(i,2); ToA_Y(i,2)];
    Pos_3 = [ToA_X(i,3); ToA_Y(i,3)];
    Velocity = (Pos_2 - Pos_1) ./dt;
    w_2 = Pos_3 - A * Pos_2 - Velocity .*dt;
    w = w + w_2;
end

w_avg = w ./iter;

for i = 1:iter
    Pos_1 = [ToA_X(i,1); ToA_Y(i,1)];
    Pos_2 = [ToA_X(i,2); ToA_Y(i,2)];
    Pos_3 = [ToA_X(i,3); ToA_Y(i,3)];
    Velocity = (Pos_2 - Pos_1) ./dt;
    w_2 = Pos_3 - A * Pos_2 - Velocity.*dt + w_avg;
    Q = Q + w_2 * w_2';
end

Q_matrix = Q/iter;