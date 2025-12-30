%% compute_transfer_entropy_full.m
% 完整版传递熵计算模块
% 整合第四章 TE_main.m
%
% 指标：
%   TE_E2B  - 环境→行为传递熵

function sim_log = compute_transfer_entropy_full(sim_log, cfg)
%% 参数
T = cfg.basic.T;
NR = cfg.basic.NR;
NU = cfg.basic.NU;

tau_range = cfg.entropy.tau_range;  % 时滞扫描范围

fprintf('  [TE] 计算传递熵...\n');

%% 1. 构建环境状态序列
% 环境状态 = 雷达参数变化事件
E = zeros(NR, T, 3);  % [雷达, 时间, 维度(freq/power/angle)]

for r = 1:NR
    E(r, :, 1) = sim_log.radar(r).freq;
    E(r, :, 2) = sim_log.radar(r).power;
    E(r, :, 3) = sim_log.radar(r).angle;
end

% 差分序列（检测变化点）
dE = zeros(NR, T, 3);
for r = 1:NR
    for d = 1:3
        dE(r, 2:T, d) = abs(diff(E(r, :, d))) > 0.01;
    end
end

% 综合环境变化序列
E_combined = squeeze(sum(sum(dE, 1), 3));  % [1 x T]
E_combined = E_combined > 0;

%% 2. 构建行为状态序列
% 行为状态 = 无人机干扰参数
B = zeros(NU, T, 3);

for i = 1:NU
    B(i, :, 1) = sim_log.uav_jam(i).freq;
    B(i, :, 2) = sim_log.uav_jam(i).power;
    B(i, :, 3) = sim_log.uav_jam(i).az;
end

% 差分序列
dB = zeros(NU, T, 3);
for i = 1:NU
    for d = 1:3
        dB(i, 2:T, d) = abs(diff(B(i, :, d))) > 0.01;
    end
end

% 综合行为变化序列
B_combined = squeeze(sum(sum(dB, 1), 3));  % [1 x T]
B_combined = B_combined > 0;

%% 3. 离散化状态序列
n_bins = 5;

% 环境状态离散化（基于变化强度）
E_disc = discretize_sequence(E_combined, n_bins);

% 行为状态离散化（基于变化强度）
B_disc = discretize_sequence(B_combined, n_bins);

%% 4. 扫描时滞计算传递熵
TE_tau = zeros(1, length(tau_range));

for tau_idx = 1:length(tau_range)
    tau = tau_range(tau_idx);
    
    % 确保有足够的历史数据
    t_start = max(tau + 1, 2);
    
    if t_start >= T
        continue;
    end
    
    % 构建联合分布
    % TE(E→B) = H(B_t | B_{t-1}) - H(B_t | B_{t-1}, E_{t-tau})
    
    % 计算条件熵 H(B_t | B_{t-1})
    H_B_given_Bpast = compute_conditional_entropy(B_disc, B_disc, 1, t_start, T);
    
    % 计算条件熵 H(B_t | B_{t-1}, E_{t-tau})
    H_B_given_Bpast_Epast = compute_conditional_entropy_joint(B_disc, B_disc, E_disc, 1, tau, t_start, T);
    
    % 传递熵
    TE_tau(tau_idx) = max(0, H_B_given_Bpast - H_B_given_Bpast_Epast);
end

% 选择最优时滞的传递熵
[TE_max, best_tau_idx] = max(TE_tau);
best_tau = tau_range(best_tau_idx);

fprintf('  [TE] 最优时滞: %d, 传递熵: %.4f\n', best_tau, TE_max);

%% 5. 构建时序传递熵
for t = 1:T
    if t <= max(tau_range) + 1
        sim_log.entropy.TE_E2B(t) = 0;
    else
        % 使用滑动窗口估计
        window_size = 10;
        t_start_w = max(1, t - window_size);
        
        E_window = E_disc(t_start_w:t);
        B_window = B_disc(t_start_w:t);
        
        if length(E_window) > best_tau + 1
            H1 = compute_conditional_entropy(B_window, B_window, 1, best_tau+1, length(B_window));
            H2 = compute_conditional_entropy_joint(B_window, B_window, E_window, 1, best_tau, best_tau+1, length(B_window));
            sim_log.entropy.TE_E2B(t) = max(0, H1 - H2);
        else
            sim_log.entropy.TE_E2B(t) = TE_max * 0.5;  % 默认值
        end
    end
end

fprintf('  [TE] 完成\n');

end

%% ==================== 辅助函数 ====================

function seq_disc = discretize_sequence(seq, n_bins)
% 将连续序列离散化
seq_min = min(seq);
seq_max = max(seq);

if seq_max == seq_min
    seq_disc = ones(size(seq));
else
    seq_disc = floor((seq - seq_min) / (seq_max - seq_min + 1e-10) * n_bins) + 1;
    seq_disc = max(1, min(n_bins, seq_disc));
end
end

function H = compute_conditional_entropy(X, Y, delay_y, t_start, t_end)
% 计算条件熵 H(X_t | Y_{t-delay_y})
n_bins = 5;

% 构建联合分布
joint_counts = zeros(n_bins, n_bins);

for t = t_start:t_end
    if t - delay_y < 1
        continue;
    end
    
    x_val = min(n_bins, max(1, round(X(t))));
    y_val = min(n_bins, max(1, round(Y(t - delay_y))));
    
    joint_counts(x_val, y_val) = joint_counts(x_val, y_val) + 1;
end

% 归一化
joint_prob = joint_counts / (sum(joint_counts(:)) + 1e-10);

% 计算边缘分布
p_y = sum(joint_prob, 1);

% 计算条件熵
H = 0;
for x = 1:n_bins
    for y = 1:n_bins
        if joint_prob(x, y) > 1e-10 && p_y(y) > 1e-10
            p_x_given_y = joint_prob(x, y) / p_y(y);
            H = H - joint_prob(x, y) * log2(p_x_given_y + 1e-10);
        end
    end
end

H = max(0, H);
end

function H = compute_conditional_entropy_joint(X, Y, Z, delay_y, delay_z, t_start, t_end)
% 计算条件熵 H(X_t | Y_{t-delay_y}, Z_{t-delay_z})
n_bins = 5;

% 构建三元联合分布
joint_counts = zeros(n_bins, n_bins, n_bins);

for t = t_start:t_end
    if t - delay_y < 1 || t - delay_z < 1
        continue;
    end
    
    x_val = min(n_bins, max(1, round(X(t))));
    y_val = min(n_bins, max(1, round(Y(t - delay_y))));
    z_val = min(n_bins, max(1, round(Z(t - delay_z))));
    
    joint_counts(x_val, y_val, z_val) = joint_counts(x_val, y_val, z_val) + 1;
end

% 归一化
total = sum(joint_counts(:)) + 1e-10;
joint_prob = joint_counts / total;

% 计算边缘分布 P(Y, Z)
p_yz = squeeze(sum(joint_prob, 1));

% 计算条件熵
H = 0;
for x = 1:n_bins
    for y = 1:n_bins
        for z = 1:n_bins
            if joint_prob(x, y, z) > 1e-10 && p_yz(y, z) > 1e-10
                p_x_given_yz = joint_prob(x, y, z) / p_yz(y, z);
                H = H - joint_prob(x, y, z) * log2(p_x_given_yz + 1e-10);
            end
        end
    end
end

H = max(0, H);
end

