% function [Q, w_k_avg, w_k_list] = Q_Matrix(dt, exactPos, iter, ToA_X, ToA_Y)
%     sum_w_k_1 = 0;
%     sum_w_k_2 = 0;
%     A = eye(2);
%     w_k_1_list = zeros(iter, 1); % 오차 저장용
%     w_k_2_list = zeros(iter, 1); % 오차 저장용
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
%         w_k_1_list(i) = w_k_1(i); % 리스트에 저장
%         w_k_2_list(i) = w_k_2(i); % 리스트에 저장
%     end
%     w_k_list = [w_k_1_list; w_k_2_list];
%     w_k_1_avg = sum_w_k_1/iter;
%     w_k_2_avg = sum_w_k_2/iter;
%     w_k_avg = [w_k_1_avg; w_k_2_avg];
% 
%     for i = 1:iter
%         q = [(w_k_1(i) - w_k_1_avg); (w_k_2(i) - w_k_2_avg)];
%         qqT(:,:,i)= q*q';
% 
%     end
%     Q = mean(qqT, 3);
% end

function [Q, w_k_avg, w_k_list] = Q_Matrix(dt, exactPos, iter, ToA_X, ToA_Y)
    sum_w_k_1 = 0;
    sum_w_k_2 = 0;
    Q_sum = zeros(2);
    A = eye(2);
    w_k_1_list = zeros(iter, 1); % 오차 저장용
    w_k_2_list = zeros(iter, 1); % 오차 저장용

    for i=1:iter
        for j=1:2
            x_k(:, 2) = [ToA_X(i, j); ToA_Y(i, j)];
        end
        Velocity = (x_k(:, 2) - x_k(:, 1))./dt;
        x_k_pre = [ToA_X(i, 2); ToA_Y(i, 2)] + Velocity.*dt; 
        w_k_1(i) = (exactPos(3, 1) - x_k_pre(1));
        w_k_2(i) = (exactPos(3, 2) - x_k_pre(2));

        sum_w_k_1 = sum_w_k_1 + w_k_1(i);
        sum_w_k_2 = sum_w_k_2 + w_k_2(i);

        w_k_1_list(i) = w_k_1(i); % 리스트에 저장
        w_k_2_list(i) = w_k_2(i); % 리스트에 저장
    end
    w_k_1_avg = sum_w_k_1/iter;
    w_k_2_avg = sum_w_k_2/iter;
    w_k_avg = [w_k_1_avg; w_k_2_avg];
    w_k_list = [w_k_1_list; w_k_2_list];
    for i = 1:iter
        for j = 1:2
            x_k(:,j) = [ToA_X(i, j); ToA_Y(i, j)];
        end
        Velocity = (x_k(:, 2) - x_k(:, 1))/dt;
        x_k_pre = [ToA_X(i, 2); ToA_Y(i, 2)] + Velocity*dt + w_k_avg;
        w_k_1(i) = (exactPos(3, 1) - x_k_pre(1));
        w_k_2(i) = (exactPos(3, 2) - x_k_pre(2));

        w_k_1_list(i) = w_k_1(i); % 리스트에 저장
        w_k_2_list(i) = w_k_2(i); % 리스트에 저장
    end
    for k = 1:iter
        factor = [w_k_1(k); w_k_2(k)];
        Q_sum = Q_sum + factor*factor';
    end
    Q = (Q_sum/iter);
end