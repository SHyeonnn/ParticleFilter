clear all;
clc;
format long;

timeLog = struct();
MaxNumforPositioningAccuracy = 1e3; % iteration 횟수 (빠른 결과 확인 1e2/3)

NoiseVar = [0.01, 0.1, 1, 10, 100];
Npoints = 10;

dt = 0.1; % second[s]
d1 = 10; % meter[m]
d2 = 10;

Anchor1Pos = [0 d2];
Anchor2Pos = [0 0];
Anchor3Pos = [d1 0];
Anchor4Pos = [d1 d2];
AnchorPos = [Anchor1Pos; Anchor2Pos; Anchor3Pos; Anchor4Pos];

for i=1:Npoints 
    exactPosX(i, :) = i;
    exactPosY(i, :) = i;
    exactPos = [exactPosX exactPosY]; % 10 by 2
end

% rangingfromAnchor_001 (NoiseVar = 0.01)
rangingfromAnchor1_001 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor1Pos, NoiseVar(1));
rangingfromAnchor2_001 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor2Pos, NoiseVar(1));
rangingfromAnchor3_001 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor3Pos, NoiseVar(1));
rangingfromAnchor4_001 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor4Pos, NoiseVar(1));

% rangingfromAnchor_01 (NoiseVar = 0.1)
rangingfromAnchor1_01 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor1Pos, NoiseVar(2));
rangingfromAnchor2_01 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor2Pos, NoiseVar(2));
rangingfromAnchor3_01 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor3Pos, NoiseVar(2));
rangingfromAnchor4_01 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor4Pos, NoiseVar(2));

% rangingfromAnchor_1 (NoiseVar = 1)
rangingfromAnchor1_1 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor1Pos, NoiseVar(3));
rangingfromAnchor2_1 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor2Pos, NoiseVar(3));
rangingfromAnchor3_1 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor3Pos, NoiseVar(3));
rangingfromAnchor4_1 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor4Pos, NoiseVar(3));

% rangingfromAnchor_10 (NoiseVar = 10)
rangingfromAnchor1_10 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor1Pos, NoiseVar(4));
rangingfromAnchor2_10 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor2Pos, NoiseVar(4));
rangingfromAnchor3_10 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor3Pos, NoiseVar(4));
rangingfromAnchor4_10 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor4Pos, NoiseVar(4));

% rangingfromAnchor_100 (NoiseVar = 100)
rangingfromAnchor1_100 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor1Pos, NoiseVar(5));
rangingfromAnchor2_100 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor2Pos, NoiseVar(5));
rangingfromAnchor3_100 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor3Pos, NoiseVar(5));
rangingfromAnchor4_100 = Measurement(MaxNumforPositioningAccuracy, Npoints, exactPos, Anchor4Pos, NoiseVar(5));
%% ToA Algorithm
tic
[all_gap_pos_toa_001, ToA_X_001, ToA_Y_001] = ToA_Alg(MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001);
[all_gap_pos_toa_01, ToA_X_01, ToA_Y_01] = ToA_Alg(MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01);
[all_gap_pos_toa_1, ToA_X_1, ToA_Y_1] = ToA_Alg(MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1);
[all_gap_pos_toa_10, ToA_X_10, ToA_Y_10] = ToA_Alg(MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10);
[all_gap_pos_toa_100, ToA_X_100, ToA_Y_100] = ToA_Alg(MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100);
timeLog.ToA = toc; % ToA 수행 시간 저장

%% ToA with LPF Algorithm
alpha = 0:0.1:1;
% all_loc_gap_LPF_5 = zeros(length(alpha), length(NoiseVar));
% for i =1:length(all_loc_gap_LPF_5)
% [all_loc_gap_LPF_5(i, 1)] = ToA_LPF(alpha(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001);
% [all_loc_gap_LPF_5(i, 2)] = ToA_LPF(alpha(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01);
% [all_loc_gap_LPF_5(i, 3)] = ToA_LPF(alpha(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1);
% [all_loc_gap_LPF_5(i, 4)] = ToA_LPF(alpha(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10);
% [all_loc_gap_LPF_5(i, 5)] = ToA_LPF(alpha(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100);
% end
tic
[all_loc_gap_LPF_001] =ToA_LPF(alpha(1), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001); % alpha = 0
[all_loc_gap_LPF_01] = ToA_LPF(alpha(1), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01); % alpha = 0
[all_loc_gap_LPF_1] = ToA_LPF(alpha(3), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1); % alpha = 0.2
[all_loc_gap_LPF_10] = ToA_LPF(alpha(6), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10); % alpha = 0.5
[all_loc_gap_LPF_100] = ToA_LPF(alpha(8), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100); % alpha = 0.7
timeLog.LPF = toc; % ToA_LPF 수행 시간 저장

% Q Matrix implement
[Q_001, w_k_avg_001] = Q_Matrix(dt, exactPos, MaxNumforPositioningAccuracy, ToA_X_001, ToA_Y_001);
[Q_01, w_k_avg_01] = Q_Matrix(dt, exactPos, MaxNumforPositioningAccuracy, ToA_X_01, ToA_Y_01);
[Q_1, w_k_avg_1] = Q_Matrix(dt, exactPos, MaxNumforPositioningAccuracy, ToA_X_1, ToA_Y_1);
[Q_10, w_k_avg_10]= Q_Matrix(dt, exactPos, MaxNumforPositioningAccuracy, ToA_X_10, ToA_Y_10);
[Q_100, w_k_avg_100]= Q_Matrix(dt, exactPos, MaxNumforPositioningAccuracy, ToA_X_100, ToA_Y_100);

% R Matrix implement
[R_001] = R_Matrix(MaxNumforPositioningAccuracy, Npoints, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001, NoiseVar(1));
[R_01] = R_Matrix(MaxNumforPositioningAccuracy, Npoints, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01, NoiseVar(2));
[R_1] = R_Matrix(MaxNumforPositioningAccuracy, Npoints, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1, NoiseVar(3));
[R_10] = R_Matrix(MaxNumforPositioningAccuracy, Npoints, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10, NoiseVar(4));
[R_100] = R_Matrix(MaxNumforPositioningAccuracy, Npoints, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100, NoiseVar(5));

%% ToA with Prediction Algorithm
% alpha = 0:0.1:1
% all_loc_gap_Pred_5 = zeros(length(alpha), length(NoiseVar));
% for i = 1:length(alpha)
%     [all_loc_gap_Pred_5(i, 1)] = ToA_Pred(alpha(i), dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001, w_k_avg_001);
%     [all_loc_gap_Pred_5(i, 2)] = ToA_Pred(alpha(i), dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01, w_k_avg_01);
%     [all_loc_gap_Pred_5(i, 3)] = ToA_Pred(alpha(i), dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1, w_k_avg_1);
%     [all_loc_gap_Pred_5(i, 4)] = ToA_Pred(alpha(i), dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10, w_k_avg_10);
%     [all_loc_gap_Pred_5(i, 5)] = ToA_Pred(alpha(i), dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100, w_k_avg_100);
% end
tic
[all_loc_gap_Pred_001] = ToA_Pred(alpha(1), dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001, w_k_avg_001); % alpha = 0
[all_loc_gap_Pred_01] = ToA_Pred(alpha(1), dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01, w_k_avg_01); % alpha = 0
[all_loc_gap_Pred_1] = ToA_Pred(alpha(2), dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1, w_k_avg_1); % alpha = 0.1
[all_loc_gap_Pred_10] = ToA_Pred(alpha(3), dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10, w_k_avg_10); % alpha = 0.2
[all_loc_gap_Pred_100] = ToA_Pred(alpha(3), dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100, w_k_avg_100); % alpha = 0.2
timeLog.ToA_Pred = toc; % ToA_Pred 수행 시간 저장

% Kalman Filter
tic
[all_gap_pos_KF_001, Trace_P_001] = KF(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001, ToA_X_001, ToA_Y_001, Q_001, w_k_avg_001, NoiseVar(1));
[all_gap_pos_KF_01, Trace_P_01] = KF(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01, ToA_X_01, ToA_Y_01, Q_01, w_k_avg_01, NoiseVar(2));
[all_gap_pos_KF_1, Trace_P_1] = KF(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1, ToA_X_1, ToA_Y_1, Q_1, w_k_avg_1, NoiseVar(3));
[all_gap_pos_KF_10, Trace_P_10] = KF(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10, ToA_X_10, ToA_Y_10, Q_10, w_k_avg_10, NoiseVar(4));
[all_gap_pos_KF_100, Trace_P_100] = KF(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100, ToA_X_100, ToA_Y_100, Q_100, w_k_avg_100, NoiseVar(5));
timeLog.KF = toc; % Kalman Filter 수행 시간 저장

% Kalman Filter with diagonal Q matrix
tic
[all_gap_pos_KF_diagQ_001, Trace_P_diagQ_001] = KF_diagQ(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001, ToA_X_001, ToA_Y_001, Q_001, w_k_avg_001, NoiseVar(1));
[all_gap_pos_KF_diagQ_01, Trace_P_diagQ_01] = KF_diagQ(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01, ToA_X_01, ToA_Y_01, Q_01, w_k_avg_01, NoiseVar(2));
[all_gap_pos_KF_diagQ_1, Trace_P_diagQ_1] = KF_diagQ(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1, ToA_X_1, ToA_Y_1, Q_1, w_k_avg_1, NoiseVar(3));
[all_gap_pos_KF_diagQ_10, Trace_P_diagQ_10] = KF_diagQ(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10, ToA_X_10, ToA_Y_10, Q_10, w_k_avg_10, NoiseVar(4));
[all_gap_pos_KF_diagQ_100, Trace_P_diagQ_100] = KF_diagQ(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100, ToA_X_100, ToA_Y_100, Q_100, w_k_avg_100, NoiseVar(5));
timeLog.KF_diagQ = toc; % Kalman Filter with Diagonal Q 수행 시간 저장

% Kalman Filter with gamma1_Q
gamma1 = 0:0.1:1;
tic
all_loc_gap_KF_gammaQ_5 = zeros(length(gamma1), length(NoiseVar));
for i=1:length(gamma1)
    [all_loc_gap_KF_gammaQ_5(i, 1)] = KF_gammaQ(dt, gamma1(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001, ToA_X_001, ToA_Y_001, Q_001, w_k_avg_001, NoiseVar(1));
    [all_loc_gap_KF_gammaQ_5(i, 2)] = KF_gammaQ(dt, gamma1(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01, ToA_X_01, ToA_Y_01, Q_01, w_k_avg_01, NoiseVar(2));
    [all_loc_gap_KF_gammaQ_5(i, 3)] = KF_gammaQ(dt, gamma1(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1, ToA_X_1, ToA_Y_1, Q_1, w_k_avg_1, NoiseVar(3));
    [all_loc_gap_KF_gammaQ_5(i, 4)] = KF_gammaQ(dt, gamma1(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10, ToA_X_10, ToA_Y_10, Q_10, w_k_avg_10, NoiseVar(4));
    [all_loc_gap_KF_gammaQ_5(i, 5)] = KF_gammaQ(dt, gamma1(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100, ToA_X_100, ToA_Y_100, Q_100, w_k_avg_100, NoiseVar(5));
end
% [all_loc_gap_KF_gammaQ_001] = KF_gammaQ(dt, gamma(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001, ToA_X_001, ToA_Y_001, Q_001, w_k_avg_001, NoiseVar(1)); % gamma = 0.2
% [all_loc_gap_KF_gammaQ_01] = KF_gammaQ(dt, gamma(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01, ToA_X_01, ToA_Y_01, Q_01, w_k_avg_01, NoiseVar(2)); % gamma = 0.4
% [all_loc_gap_KF_gammaQ_1] = KF_gammaQ(dt, gamma(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1, ToA_X_1, ToA_Y_1, Q_1, w_k_avg_1, NoiseVar(3)); % gamma = 0.5
% [all_loc_gap_KF_gammaQ_10] = KF_gammaQ(dt, gamma(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10, ToA_X_10, ToA_Y_10, Q_10, w_k_avg_10, NoiseVar(4)); % gamma = 0.4
% [all_loc_gap_KF_gammaQ_100] = KF_gammaQ(dt, gamma(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100, ToA_X_100, ToA_Y_100, Q_100, w_k_avg_100, NoiseVar(5)); % gamma = 0.3
timeLog.KF_gammaQ = toc; % Kalman Filter with gamma1_Q 수행 시간 저장

% Kalman Filter with gamma2_Q
tic
gamma2 = 0:0.1:1;
all_loc_gap_KF_gammaQ2_5 = zeros(length(gamma2), length(NoiseVar));
for i=1:length(gamma2)
    [all_loc_gap_KF_gammaQ2_5(i, 1)] = KF_gammaQ2(dt, gamma2(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001, ToA_X_001, ToA_Y_001, Q_001, w_k_avg_001, NoiseVar(1));
    [all_loc_gap_KF_gammaQ2_5(i, 2)] = KF_gammaQ2(dt, gamma2(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01, ToA_X_01, ToA_Y_01, Q_01, w_k_avg_01, NoiseVar(2));
    [all_loc_gap_KF_gammaQ2_5(i, 3)] = KF_gammaQ2(dt, gamma2(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1, ToA_X_1, ToA_Y_1, Q_1, w_k_avg_1, NoiseVar(3));
    [all_loc_gap_KF_gammaQ2_5(i, 4)] = KF_gammaQ2(dt, gamma2(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10, ToA_X_10, ToA_Y_10, Q_10, w_k_avg_10, NoiseVar(4));
    [all_loc_gap_KF_gammaQ2_5(i, 5)] = KF_gammaQ2(dt, gamma2(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100, ToA_X_100, ToA_Y_100, Q_100, w_k_avg_100, NoiseVar(5));
end
% [all_loc_gap_KF_gammaQ2_001] = KF_gammaQ2(dt, gamma(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001, ToA_X_001, ToA_Y_001, Q_001, w_k_avg_001, NoiseVar(1)); % gamma = 0.3
% [all_loc_gap_KF_gammaQ2_01] = KF_gammaQ2(dt, gamma(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01, ToA_X_01, ToA_Y_01, Q_01, w_k_avg_01, NoiseVar(2)); % gamma = 0.2
% [all_loc_gap_KF_gammaQ2_1] = KF_gammaQ2(dt, gamma(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1, ToA_X_1, ToA_Y_1, Q_1, w_k_avg_1, NoiseVar(3)); % gamma = 0.1
% [all_loc_gap_KF_gammaQ2_10] = KF_gammaQ2(dt, gamma(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10, ToA_X_10, ToA_Y_10, Q_10, w_k_avg_10, NoiseVar(4)); % gamma = 0.2
% [all_loc_gap_KF_gammaQ2_100] = KF_gammaQ2(dt, gamma(i), MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100, ToA_X_100, ToA_Y_100, Q_100, w_k_avg_100, NoiseVar(5)); % gamma = 0.4
timeLog.KF_gamma2Q = toc; % Kalman Filter with gamma2_Q 수행 시간 저장

% KF with diag(H*Pred_P_k*H' + R) % 성능이 매우 열악함 -> 개선 필요
tic
[all_gap_pos_KF_diagK_001, Trace_P_diagK_001] = KF_diagK(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_001, rangingfromAnchor2_001, rangingfromAnchor3_001, rangingfromAnchor4_001, ToA_X_001, ToA_Y_001, Q_001, w_k_avg_001, NoiseVar(1));
[all_gap_pos_KF_diagK_01, Trace_P_diagK_01] = KF_diagK(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_01, rangingfromAnchor2_01, rangingfromAnchor3_01, rangingfromAnchor4_01, ToA_X_01, ToA_Y_01, Q_01, w_k_avg_01, NoiseVar(2));
[all_gap_pos_KF_diagK_1, Trace_P_diagK_1] = KF_diagK(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_1, rangingfromAnchor2_1, rangingfromAnchor3_1, rangingfromAnchor4_1, ToA_X_1, ToA_Y_1, Q_1, w_k_avg_1, NoiseVar(3));
[all_gap_pos_KF_diagK_10, Trace_P_diagK_10] = KF_diagK(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_10, rangingfromAnchor2_10, rangingfromAnchor3_10, rangingfromAnchor4_10, ToA_X_10, ToA_Y_10, Q_10, w_k_avg_10, NoiseVar(4));
[all_gap_pos_KF_diagK_100, Trace_P_diagK_100] = KF_diagK(dt, MaxNumforPositioningAccuracy, Npoints, exactPos, rangingfromAnchor1_100, rangingfromAnchor2_100, rangingfromAnchor3_100, rangingfromAnchor4_100, ToA_X_100, ToA_Y_100, Q_100, w_k_avg_100, NoiseVar(5));
timeLog.KF_diagK = toc; % Kalman Filter with diag(H*Pred_P_k*H' + R) 수행 시간 저장
%% Particle Filter
[all_gap_pos_PF_001] = ToA_PF(dt, Npoints, MaxNumforPositioningAccuracy, exactPos, Q_001, w_k_avg_001, NoiseVar(1), ToA_X_001, ToA_Y_001);
[all_gap_pos_PF_01] = ToA_PF(dt, Npoints, MaxNumforPositioningAccuracy, exactPos, Q_01, w_k_avg_01, NoiseVar(2), ToA_X_01, ToA_Y_01);
[all_gap_pos_PF_1] = ToA_PF(dt, Npoints, MaxNumforPositioningAccuracy, exactPos, Q_1, w_k_avg_1, NoiseVar(3), ToA_X_1, ToA_Y_1);
[all_gap_pos_PF_10] = ToA_PF(dt, Npoints, MaxNumforPositioningAccuracy, exactPos, Q_10, w_k_avg_10, NoiseVar(4), ToA_X_10, ToA_Y_10);
[all_gap_pos_PF_100] = ToA_PF(dt, Npoints, MaxNumforPositioningAccuracy, exactPos, Q_100, w_k_avg_100, NoiseVar(5), ToA_X_100, ToA_Y_100);

%%
% loc_gap_LPF_5 = min(all_loc_gap_LPF_5, [], 1); % 분산 별(col) err가 가장 낮은 값들만 선정함
% loc_gap_Pred_5 = min(all_loc_gap_Pred_5, [], 1);

loc_gap_LPF_5 = [all_loc_gap_LPF_001 all_loc_gap_LPF_01 all_loc_gap_LPF_1 all_loc_gap_LPF_10 all_loc_gap_LPF_100];
loc_gap_ToA_5 = [all_gap_pos_toa_001 all_gap_pos_toa_01 all_gap_pos_toa_1 all_gap_pos_toa_10 all_gap_pos_toa_100];
loc_gap_Pred_5 = [all_loc_gap_Pred_001 all_loc_gap_Pred_01 all_loc_gap_Pred_1 all_loc_gap_Pred_10 all_loc_gap_Pred_100];
loc_gap_KF_5 = [all_gap_pos_KF_001 all_gap_pos_KF_01 all_gap_pos_KF_1 all_gap_pos_KF_10 all_gap_pos_KF_100];
loc_gap_KF_DiagQ_5 = [all_gap_pos_KF_diagQ_001 all_gap_pos_KF_diagQ_01 all_gap_pos_KF_diagQ_1 all_gap_pos_KF_diagQ_10 all_gap_pos_KF_diagQ_100];
loc_gap_KF_DiagK_5 = [all_gap_pos_KF_diagK_001 all_gap_pos_KF_diagK_01 all_gap_pos_KF_diagK_1 all_gap_pos_KF_diagK_10 all_gap_pos_KF_diagK_100];
loc_gap_KF_gammaQ_5 = min(all_loc_gap_KF_gammaQ_5, [], 1);
loc_gap_KF_gammaQ2_5 = min(all_loc_gap_KF_gammaQ2_5, [], 1);
% loc_gap_KF_gammaQ_5 = [all_loc_gap_KF_gammaQ_001 all_loc_gap_KF_gammaQ_01 all_loc_gap_KF_gammaQ_1 all_loc_gap_KF_gammaQ_10 all_loc_gap_KF_gammaQ_100];
% loc_gap_KF_gammaQ2_5 = [all_loc_gap_KF_gammaQ2_001 all_loc_gap_KF_gammaQ2_01 all_loc_gap_KF_gammaQ2_1 all_loc_gap_KF_gammaQ2_10 all_loc_gap_KF_gammaQ2_100];
loc_gap_PF = [all_gap_pos_PF_001 all_gap_pos_PF_01 all_gap_pos_PF_1 all_gap_pos_PF_10 all_gap_pos_PF_100];

% Plot
figure(1);
semilogx(NoiseVar, loc_gap_ToA_5, '-bo', 'MarkerIndices', 1:5);
hold on
grid on
semilogx(NoiseVar, loc_gap_LPF_5, '-yo', 'MarkerIndices', 1:5);
% semilogx(NoiseVar, loc_gap_Pred_5, '-go', 'MarkerIndices', 1:5);
semilogx(NoiseVar, loc_gap_KF_5, '-ko', 'MarkerIndices', 1:5);
% semilogx(NoiseVar, loc_gap_KF_DiagQ_5, '-ro', 'MarkerIndices', 1:5);
% semilogx(NoiseVar, loc_gap_KF_DiagK_5, '-o', 'Color', [0.5, 0.2, 0.8], 'MarkerIndices', 1:5); % 성능이 매우 열악함
semilogx(NoiseVar, loc_gap_KF_gammaQ_5, '-mo', 'MarkerIndices', 1:5);
semilogx(NoiseVar, loc_gap_KF_gammaQ2_5, '-co', 'MarkerIndices', 1:5);
semilogx(NoiseVar, loc_gap_PF, '-o', 'Color', [0.5, 0.2, 0.8], 'MarkerIndices', 1:5);
hold off

title('Location Accuracy Evaluation');
% legend('TOA', 'LPF based on ToA', 'Prediction based on ToA', 'KF', 'KF with Diagonal Q', 'KF with gammaQ', 'KF with gammaQ2', 'PF', 'Location', 'northwest');
legend('TOA', 'LPF based on ToA', 'KF', 'KF with gammaQ', 'KF with gamma2Q', 'PF based on ToA', 'Location', 'northwest');
xlabel('Noise Variance');
ylabel('Location error (m)');

% 실행 시간 출력 및 저장
filterNames = fieldnames(timeLog);
executionTimes = zeros(length(filterNames), 1); 

for i = 1:length(filterNames)
    executionTimes(i) = timeLog.(filterNames{i}); % 실행 시간 저장
end

% figure(2);
% bar(executionTimes, 'FaceColor', [0.5, 0, 0.5]); % 실행 시간을 막대 그래프로 출력
% xticks(1:length(filterNames));
% xticklabels(filterNames); 
% grid on
% title('Execution Time for Each Filter');
% xlabel('Filter');
% ylabel('Time Log (seconds)');

Trace_P_KF = [Trace_P_001; Trace_P_01; Trace_P_1; Trace_P_10; Trace_P_100];
Trace_P_KF_diagQ = [Trace_P_diagQ_001; Trace_P_diagQ_01; Trace_P_diagQ_1; Trace_P_diagQ_10; Trace_P_diagQ_100];
Trace_P_KF_diagK = [Trace_P_diagK_001; Trace_P_diagK_01; Trace_P_diagK_1; Trace_P_diagK_10; Trace_P_diagK_100];

% for k =3:7
%     figure(k)
%     plot(2:10, Trace_P_KF(k-2, :), '-o');
%     grid on
%     hold on
%     title('Trace P of KF');
%     xlabel('Step')
%     ylabel('Trace value')
% end

% for k =3:7
%     figure(k)
%     plot(2:10, Trace_P_KF_diagQ(k-2, :), '-o');
%     grid on
%     hold on
%     title('Trace P of KF with diagonal Q');
%     xlabel('Step')
%     ylabel('Trace value')
% end

% for k =3:7
%     figure(k)
%     plot(2:10, Trace_P_KF_diagK(k-2, :), '-o');
%     grid on
%     hold on
%     title('Trace P of KF with diagonal K_factor');
%     xlabel('Step')
%     ylabel('Trace value')
% end

% Q matrix Plot
display(Q_001)
display(Q_01)
display(Q_1)
display(Q_10)
display(Q_100)
