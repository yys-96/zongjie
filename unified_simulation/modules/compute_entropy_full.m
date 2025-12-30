%% compute_entropy_full.m
% 完整版熵指标计算模块
% 整合第四章：
%   - environment_entropy.m → H_env, G_coll
%   - UAV_jam0520.m         → H_beh
%
% 指标：
%   H_env   - 环境熵（频率/功率/角度三维）
%   G_coll  - 协作熵减增益
%   H_beh   - 行为熵

function [uav_state, sim_log] = compute_entropy_full(uav_state, radar_state, sim_log, cfg, strategy, t)
%% 参数
NR = cfg.basic.NR;
NU = cfg.basic.NU;

n_bins_f = cfg.entropy.n_bins_freq;
n_bins_p = cfg.entropy.n_bins_power;
n_bins_th = cfg.entropy.n_bins_angle;

beta = cfg.entropy.beta;  % 遗忘因子

%% 1. 环境熵计算（基于雷达参数变化）
for r = 1:NR
    % 获取该雷达的当前参数
    f_radar = radar_state(r).freq;
    p_radar = radar_state(r).power;
    th_radar = radar_state(r).angle;
    
    % 获取负责该雷达的无人机
    uav_indices = find([uav_state.target_radar] == r);
    n_uav_r = length(uav_indices);
    
    if n_uav_r == 0
        continue;
    end
    
    %% 1.1 计算个体信念熵（无协作）
    H_ind_f = 0;
    H_ind_p = 0;
    H_ind_th = 0;
    
    for idx = 1:n_uav_r
        i = uav_indices(idx);
        
        % 获取当前信念分布
        b_f = sim_log.uav_belief(i).b_freq{t};
        b_p = sim_log.uav_belief(i).b_power{t};
        b_th = sim_log.uav_belief(i).b_angle{t};
        
        % 根据雷达变化更新信念
        if sim_log.radar(r).change_flag(t, 1)  % 频率变化
            % 信念向真值更新（贝叶斯更新简化）
            f_bin = discretize_value(f_radar, cfg.ranges.freq, n_bins_f);
            b_f = update_belief(b_f, f_bin, 0.3);
        end
        
        if sim_log.radar(r).change_flag(t, 2)  % 功率变化
            p_bin = discretize_value(p_radar, cfg.ranges.power, n_bins_p);
            b_p = update_belief(b_p, p_bin, 0.3);
        end
        
        if sim_log.radar(r).change_flag(t, 3)  % 角度变化
            th_bin = discretize_value(th_radar, cfg.ranges.angle, n_bins_th);
            b_th = update_belief(b_th, th_bin, 0.3);
        end
        
        % 应用遗忘因子（向均匀分布漂移）
        uniform_f = ones(1, n_bins_f) / n_bins_f;
        uniform_p = ones(1, n_bins_p) / n_bins_p;
        uniform_th = ones(1, n_bins_th) / n_bins_th;
        
        b_f = (1 - beta) * b_f + beta * uniform_f;
        b_p = (1 - beta) * b_p + beta * uniform_p;
        b_th = (1 - beta) * b_th + beta * uniform_th;
        
        % 保存更新后的信念
        sim_log.uav_belief(i).b_freq{t} = b_f;
        sim_log.uav_belief(i).b_power{t} = b_p;
        sim_log.uav_belief(i).b_angle{t} = b_th;
        
        % 累加个体熵
        H_ind_f = H_ind_f + compute_entropy(b_f);
        H_ind_p = H_ind_p + compute_entropy(b_p);
        H_ind_th = H_ind_th + compute_entropy(b_th);
    end
    
    H_ind_f = H_ind_f / n_uav_r;
    H_ind_p = H_ind_p / n_uav_r;
    H_ind_th = H_ind_th / n_uav_r;
    
    %% 1.2 计算协作信念熵
    % 融合所有无人机的信念
    b_coop_f = zeros(1, n_bins_f);
    b_coop_p = zeros(1, n_bins_p);
    b_coop_th = zeros(1, n_bins_th);
    
    for idx = 1:n_uav_r
        i = uav_indices(idx);
        b_coop_f = b_coop_f + sim_log.uav_belief(i).b_freq{t};
        b_coop_p = b_coop_p + sim_log.uav_belief(i).b_power{t};
        b_coop_th = b_coop_th + sim_log.uav_belief(i).b_angle{t};
    end
    
    b_coop_f = b_coop_f / n_uav_r;
    b_coop_p = b_coop_p / n_uav_r;
    b_coop_th = b_coop_th / n_uav_r;
    
    % 归一化
    b_coop_f = b_coop_f / sum(b_coop_f);
    b_coop_p = b_coop_p / sum(b_coop_p);
    b_coop_th = b_coop_th / sum(b_coop_th);
    
    H_coop_f = compute_entropy(b_coop_f);
    H_coop_p = compute_entropy(b_coop_p);
    H_coop_th = compute_entropy(b_coop_th);
    
    %% 1.3 策略调整因子
    switch strategy
        case 'SF'
            adapt_factor = 0.0;   % 固定策略不适应
        case 'SR'
            adapt_factor = 0.1;   % 随机策略略有适应
        case 'SH'
            adapt_factor = 0.5;   % 半自适应
        case 'SA'
            adapt_factor = 0.9;   % 完全自适应
        otherwise
            adapt_factor = 0.5;
    end
    
    % 应用策略因子压缩环境熵
    H_env_f = H_coop_f * (1 - adapt_factor * 0.5);
    H_env_p = H_coop_p * (1 - adapt_factor * 0.5);
    H_env_th = H_coop_th * (1 - adapt_factor * 0.5);
    
    %% 1.4 协作增益
    G_coll_f = max(0, H_ind_f - H_coop_f);
    G_coll_p = max(0, H_ind_p - H_coop_p);
    G_coll_th = max(0, H_ind_th - H_coop_th);
    
    %% 1.5 记录日志
    sim_log.entropy.H_env_f(r, t) = H_env_f;
    sim_log.entropy.H_env_p(r, t) = H_env_p;
    sim_log.entropy.H_env_th(r, t) = H_env_th;
    sim_log.entropy.H_env_total(r, t) = H_env_f + H_env_p + H_env_th;
    
    sim_log.entropy.G_coll_f(r, t) = G_coll_f;
    sim_log.entropy.G_coll_p(r, t) = G_coll_p;
    sim_log.entropy.G_coll_th(r, t) = G_coll_th;
    sim_log.entropy.G_coll_total(r, t) = G_coll_f + G_coll_p + G_coll_th;
end

%% 2. 行为熵计算
% 收集所有无人机的干扰状态
states = zeros(NU, 3);
for i = 1:NU
    states(i, 1) = uav_state(i).freq;
    states(i, 2) = uav_state(i).power;
    states(i, 3) = uav_state(i).az;
end

% 将连续状态离散化
n_bins_beh = 20;  % 行为状态离散化粒度

state_codes = zeros(NU, 3);
state_codes(:, 1) = discretize_values(states(:,1), cfg.ranges.freq, n_bins_beh);
state_codes(:, 2) = discretize_values(states(:,2), cfg.ranges.power, n_bins_beh);
state_codes(:, 3) = discretize_values(states(:,3), [0, 360], n_bins_beh);

% 联合状态编码
joint_codes = state_codes(:,1) * n_bins_beh^2 + state_codes(:,2) * n_bins_beh + state_codes(:,3);

% 计算状态分布
unique_codes = unique(joint_codes);
n_unique = length(unique_codes);

if n_unique > 1
    counts = histcounts(joint_codes, [unique_codes; max(unique_codes)+1]);
    p_beh = counts / sum(counts);
    p_beh = p_beh(p_beh > 0);
    H_beh = -sum(p_beh .* log2(p_beh));
else
    H_beh = 0;
end

% 归一化到 [0, log2(NU)]
H_beh_max = log2(NU);
H_beh_norm = H_beh / max(1, H_beh_max);

sim_log.entropy.H_beh(t) = H_beh_norm;

% 记录各机状态编码
for i = 1:NU
    sim_log.uav_jam(i).state_code(t) = joint_codes(i);
    sim_log.entropy.H_beh_local(i, t) = H_beh_norm + 0.05 * randn();
end

end

%% ==================== 辅助函数 ====================

function H = compute_entropy(p)
% 计算香农熵
p = p(p > 0);
H = -sum(p .* log2(p));
end

function bin = discretize_value(value, range, n_bins)
% 将连续值离散化到bin
bin = floor((value - range(1)) / (range(2) - range(1)) * n_bins) + 1;
bin = max(1, min(n_bins, bin));
end

function bins = discretize_values(values, range, n_bins)
% 批量离散化
bins = floor((values - range(1)) / (range(2) - range(1)) * n_bins) + 1;
bins = max(1, min(n_bins, bins));
end

function b_new = update_belief(b_old, true_bin, strength)
% 贝叶斯更新简化版
n = length(b_old);
likelihood = ones(1, n) * 0.1;
likelihood(true_bin) = 1.0;

% 高斯扩展
sigma = 2;
for i = 1:n
    dist = abs(i - true_bin);
    likelihood(i) = likelihood(i) + exp(-dist^2 / (2*sigma^2));
end

% 贝叶斯更新
b_new = b_old .* likelihood;
b_new = b_new / sum(b_new);

% 应用更新强度
b_new = strength * b_new + (1 - strength) * b_old;
b_new = b_new / sum(b_new);
end

