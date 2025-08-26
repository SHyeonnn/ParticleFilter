% function [all_gap_loc_PF] = PF(dt, Npoints, Npt, exactPos, Q, w_k, NoiseVar)
%     err = 0;
%     A = eye(2);
%     % 1. Initalized Particles and weights Step
%     pt_1 = exactPos(1, :)' + randn(2, Npt);
%     pt_2 = exactPos(2, :)' + randn(2, Npt);
%     wt = (ones(1, Npt)) / Npt;
%     for i=1:Npt
%         vel(:, i) = (pt_2(:, i)-pt_1(:, i))/dt;
%     end
%     pt = pt_2;
% 
%     for i=1:Npoints
%         measurementData = exactPos(i, :)' + sqrt(NoiseVar)*randn(2, 1);
% 
%         % 2. Prediction Step
%         for j=1:Npt
%             processNoise = (mvnrnd(w_k, Q, 1))'; 
%             Pred_pt(:, j) = A*pt(:, j) + (vel(:, i)*dt) + processNoise;
%         end
%         % 3. Particle Weight Update Step
%         for j=1:Npt
%             diff = measurementData - Pred_pt(:, j);
%             likelihood = exp(-0.5 * (diff' * diff) / NoiseVar);
%             wt(j) = wt(j) * likelihood;    
%         end
%         % weight normalization
%         wt = wt / sum(wt);
%         % 4. Estimated state Calculate Step
%         est_x_k(:, i) = Pred_pt * wt';
%         err = err + sqrt((est_x_k(1, i)-exactPos(i, 1))^2+(est_x_k(2, i)-exactPos(i, 2))^2);
%         all_gap_loc_PF = err/Npoints;
%         % 5. Resampling Step (Using SIR Algorithm)
%         % wtc = cumsum(wt);
%         % rpt = rand(Npt, 1);
%         % [~, ind1] = sort([rpt; wtc']);
%         % ind = find(ind1 <= Npt) - [0:Npt-1]';
%         % pt = Pred_pt(:, ind);
%         % wt = (ones(1, Npt)) / Npt;
% 
%         newParticles = zeros(size(Pred_pt));
%         r = rand / Npt;
%         pointers = r : 1/Npt : 1; % 균등 간격의 포인터 생성 == 균일분포를 생성
%         cumsum_w = cumsum(wt);
%         j = 1;
%         for k = 1:Npt
%             while pointers(k) > cumsum_w(j)
%                 j = j + 1;
%             end
%             newParticles(:, k) = Pred_pt(:, j);
%         end
%         pt = newParticles; 
%         wt = ones(1, Npt) / Npt;
% 
%     end
% end

function [all_gap_loc_PF] = PF(dt, Npoints, Npt, exactPos, Q, w_k, NoiseVar)
    iter = 1000;
    run_errors = zeros(iter, 1);
    for run = 1:iter
        % 초기 파티클 생성
        init_cov = eye(2);  
        particles = mvnrnd(exactPos(1,:), init_cov, Npt); 
        weights = ones(Npt, 1) / Npt;
        x_est = zeros(Npoints, 2);

        for t = 1:Npoints
            if t > 1
                % 예측 단계
                particles = particles + mvnrnd([0, 0], Q, Npt);
            end

            % 측정값 생성
            z = exactPos(t,:) + sqrt(NoiseVar) * randn(1, 2);

            % 업데이트 단계
            for i = 1:Npt
                diff = z - particles(i, :);
                likelihood = exp(-0.5 * (diff * diff') / NoiseVar);
                weights(i) = weights(i) * likelihood;
            end

            % 가중치 정규화
            weights = weights / sum(weights);

            % 추정
            x_est(t, :) = sum(particles .* weights, 1);

            % 재샘플링
            Neff = 1 / sum(weights.^2);
            if Neff < Npt / 2
                [particles, weights] = systematicResample(particles, weights);
            end
        end

        % 평균 위치 오차 계산
        run_errors(run) = norm(x_est - exactPos, 'fro') / Npoints;
    end

    all_gap_loc_PF = mean(run_errors);
end
