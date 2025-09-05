function [all_gap_loc_PF] = ToA_PF(dt, Npoints, iter, exactPos, Q, w_k, NoiseVar, ToA_X, ToA_Y)
        numParticle = 1e3; % ToA iteration과 맞춰줄 것
        ess_th = (2/3);
        err = 0;
        pt = zeros(2, numParticle);
        pred_pt = zeros(2, numParticle);
        est_x = zeros(2, Npoints);
        v_k_1 = (mvnrnd(w_k, Q, numParticle))'; % Process Noise
        v_k_2 = (mvnrnd(w_k, Q, numParticle))'; % Process Noise

        % 1. Initalized Particles and weights Step
        pt_1 = [ToA_X(:, 1)'; ToA_Y(:, 1)']+v_k_1; % shape: (2, numPt)
        pt_2 = [ToA_X(:, 2)'; ToA_Y(:, 2)']+v_k_2; % shape: (2, numPt)
    for run=1:iter
        for i=1:Npoints
            if i<3 % calculated velocity
                pt = pt_2; % init pt를 pt_2로 설정
                for j=1:numParticle
                    velocity(:, j) = (pt_2(:, j)-pt_1(:, j))/dt; % 등속 운동 가정
                end
                est_x = [ToA_X(:, i)'; ToA_Y(:, i)'];
                err = err+norm(exactPos(i, :)'-est_x(:, i));
            else
                % (3, 3) PF 적용
                v_k_now = (mvnrnd(w_k, Q, numParticle))';   % 2×N
                weights = ones(numParticle, 1)*(1/numParticle);
                measurement = exactPos(i, :)' + (sqrt(NoiseVar) * randn(2, 1));
                for k=1:numParticle
                    pred_pt(:, k) = pt(:, k) + velocity(:, k)*dt + v_k_now(:, k);
                    R = NoiseVar * eye(2);
                    e = measurement - pred_pt(:,k);
                    likelihood = exp(-0.5 * (e' * (R \ e)));   % 기존과 동일 수식이지만 의미 명확화
                    weights(k) = weights(k)*likelihood;
                end
                weights = weights/sum(weights);
                weights = weights(:);              % 열벡터로 고정
                est_x(:, i) = pred_pt*weights;

                N_eff = 1/sum(weights.^2); % Effective Sample Size(유효 샘플 크기, ESS) N

                % SIR Algorithm
                if N_eff < numParticle*ess_th
                    wt_cdf = cumsum(weights); % 가중치의 cdf 계산
                    wt_cdf(end) = 1; % cdf의 최종 합이 1이 아닐 때를 대비한 코드
                    r = rand(numParticle, 1);
                    % A = sort([r; wt_cdf]);
                    [~, idx1] = sort([r; wt_cdf]);
                    idx = find(idx1<=numParticle)-(0:numParticle-1)';

                    pt = pred_pt(:, idx);
                    weights = ones(numParticle, 1)/numParticle;
                else
                    pt = pred_pt;
                end
                err = err+norm(exactPos(i, :)'-est_x(:, i));
            end
        end
    end
    all_gap_loc_PF = err / (iter*Npoints);
end

%% 
% function [all_gap_loc_PF] = ToA_PF(dt, Npoints, exactPos, Q, w_k, NoiseVar, ToA_X, ToA_Y)
%     numParticle = 1e3; % ToA iteration과 맞춰줄 것
%     err = 0;
%     % process noise 수정 필요
%     v_k = (mvnrnd(w_k, Q, numParticle))'; % Process Noise
%     pt = zeros(2, numParticle);
%     pred_pt = zeros(2, numParticle);
%     est_x = zeros(2, Npoints);
% 
%     % 1. Initalized Particles and weights Step
%     pt_1 = [ToA_X(:, 1)'; ToA_Y(:, 1)']+v_k; % shape: (2, numPt)
%     pt_2 = [ToA_X(:, 2)'; ToA_Y(:, 2)']+v_k; % shape: (2, numPt)
%     for i=2:Npoints
%         if i<3 % calculated velocity
%             pt = pt_2; % init pt를 pt_2로 설정
%             for j=1:numParticle
%                 velocity(:, j) = (pt_2(:, j)-pt_1(:, j))/dt;
%             end
%         else
%         weights = ones(numParticle, 1)*(1/numParticle);
%         measurement = exactPos(i, :)' + (sqrt(NoiseVar) * randn(2, 1));
%         for k=1:numParticle
%             pred_pt(:, k) = pt(:, k) + velocity(:, k)*dt + v_k(:, k);
%             diff = measurement-pred_pt(:, k);
%             likelihood = exp(-0.5 * (diff'*diff) / NoiseVar);
%             weights(k) = weights(k)*likelihood;
%         end
%         weights = weights/sum(weights);
%         weights = weights(:);              % 열벡터로 고정
%         est_x(:, i) = pred_pt*weights;
% 
%         N_eff = 1/sum(weights.^2); % Effective Sample Size(유효 샘플 크기, ESS) N
% 
%         % SIR Algorithm
%         if N_eff < numParticle*(2/3)
%             wt_cdf = cumsum(weights); % 가중치의 cdf 계산
%             wt_cdf(end) = 1; % cdf의 최종 합이 1이 아닐 때를 대비한 코드
%             r = rand(numParticle, 1);
%             % A = sort([r; wt_cdf]);
%             [~, idx1] = sort([r; wt_cdf]);
%             idx = find(idx1<=numParticle)-(0:numParticle-1)';
% 
%             pt = pred_pt(:, idx);
%             weights = ones(numParticle, 1)/numParticle;
%         else
%             pt = pred_pt;
%         end
%         err = err+norm(exactPos(i, :)'-est_x(:, i));
%         end
%     end
%     all_gap_loc_PF = err / (Npoints-2); % (3, 3)일 때부터의 오차만 
% end

%%
% function [all_gap_loc_PF] = PF(dt, Npoints, exactPos, Q, w_k, NoiseVar, ToA_X, ToA_Y)
%     numParticle = 1e3;
%     iter = 1e3;
%     run_errors = zeros(iter, 1);
%     for run = 1:iter
%         % 초기 파티클 생성
%         init_cov = eye(2);  
%         particles = mvnrnd(exactPos(1,:), init_cov, numParticle); 
%         weights = ones(numParticle, 1) / numParticle;
%         x_est = zeros(Npoints, 2);
% 
%         for t = 1:Npoints
%             if t > 1
%                 % 예측 단계
%                 particles = particles + mvnrnd([0, 0], Q, numParticle);
%             end
% 
%             % 측정값 생성
%             z = exactPos(t,:) + sqrt(NoiseVar) * randn(1, 2);
% 
%             % 업데이트 단계
%             for i = 1:numParticle
%                 diff = z - particles(i, :);
%                 likelihood = exp(-0.5 * (diff * diff') / NoiseVar);
%                 weights(i) = weights(i) * likelihood;
%             end
% 
%             % 가중치 정규화
%             weights = weights / sum(weights);
% 
%             % 추정
%             x_est(t, :) = sum(particles .* weights, 1);
% 
%             % 재샘플링
%             Neff = 1 / sum(weights.^2);
%             if Neff < numParticle*(1/2)
%                 [particles, weights] = systematicResample(particles, weights);
%             end
%         end
% 
%         % 평균 위치 오차 계산
%         run_errors(run) = norm(x_est - exactPos, 'fro') / Npoints;
%     end
% 
%     all_gap_loc_PF = mean(run_errors);
% end

%%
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