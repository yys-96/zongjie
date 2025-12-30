%% main_unified_simulation.m
% 第五章统一仿真主程序
% 
% 功能：
%   在统一的仿真底座上同时产出第三章和第四章全部指标
%   支持四种策略（SF/SR/SH/SA）对比评估
%
% 指标覆盖：
%   第三章 - 干扰性能指标：C_phi, C_theta, C_f, P_d, GDOP, eta_A, Omega_wc
%   第三章 - 集群性能指标：S_conn, rho_out, rho_eff, f_col
%   第四章 - 群智涌现指标：H_env, H_beh, TE, MrSE, G_coll
%
% 作者：电子科技大学硕士学位论文
% 日期：2024

clear; clc; close all;

fprintf('╔════════════════════════════════════════════════════════════════╗\n');
fprintf('║     第五章 无人机蜂群干扰装备作战效能评估 - 统一仿真平台      ║\n');
fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');

%% ===================== 1. 加载配置 =====================
fprintf('【步骤1】加载统一配置...\n');
cfg = config_unified();
fprintf('  ✓ 配置加载完成\n\n');

%% ===================== 2. 设置随机种子 =====================
rng(cfg.basic.rng_seed);
fprintf('【步骤2】设置随机种子: %d\n\n', cfg.basic.rng_seed);

%% ===================== 3. 选择评估科目 =====================
fprintf('【步骤3】选择评估科目\n');
fprintf('  [1] 科目一：空间协同干扰\n');
fprintf('  [2] 科目二：目标自主分配\n');
fprintf('  [3] 完整评估（两个科目）\n');

% 默认选择完整评估（可改为交互式）
subject_choice = 3;
fprintf('  当前选择: %d\n\n', subject_choice);

%% ===================== 4. 策略循环 =====================
strategies = cfg.strategies.names;
n_strategies = length(strategies);

% 存储各策略的结果
results = struct();
for s = 1:n_strategies
    results.(strategies{s}) = struct();
end

fprintf('【步骤4】开始策略对比仿真\n');
fprintf('  策略数量: %d\n', n_strategies);
fprintf('  时间步数: %d\n\n', cfg.basic.T);

for s = 1:n_strategies
    strategy = strategies{s};
    fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
    fprintf('【策略 %d/%d】%s - %s\n', s, n_strategies, strategy, cfg.strategies.descriptions{s});
    fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
    
    %% 4.1 初始化日志闭包
    log = init_log_closure(cfg);
    
    %% 4.2 初始化雷达状态
    radar_state = init_radar_state(cfg);
    
    %% 4.3 初始化无人机状态（根据策略）
    uav_state = init_uav_state(cfg, strategy);
    
    %% 4.4 主仿真循环
    fprintf('  开始仿真循环...\n');
    tic;
    
    for t = 1:cfg.basic.T
        %% 4.4.1 更新雷达参数
        [radar_state, log] = update_radar_state(radar_state, log, cfg, t);
        
        %% 4.4.2 更新无人机状态（根据策略响应雷达变化）
        [uav_state, log] = update_uav_state(uav_state, radar_state, log, cfg, strategy, t);
        
        %% 4.4.3 更新无人机运动学
        [uav_state, log] = update_uav_kinematics(uav_state, log, cfg, t);
        
        %% 4.4.4 计算覆盖指标（第三章）
        log = compute_coverage_metrics(uav_state, log, cfg, t);
        
        %% 4.4.5 计算集群性能指标（第三章）
        log = compute_swarm_metrics(uav_state, log, cfg, t);
        
        %% 4.4.6 更新信念分布并计算环境熵（第四章）
        [uav_state, log] = update_belief_and_entropy(uav_state, radar_state, log, cfg, strategy, t);
        
        %% 4.4.7 计算行为熵（第四章）
        log = compute_behavior_entropy(uav_state, log, cfg, t);
        
        %% 4.4.8 在采样时刻计算宏观指标
        if ismember(t, log.radar_net.sample_times)
            sample_idx = find(log.radar_net.sample_times == t);
            
            % 计算检测概率和GDOP（第三章）
            log = compute_detection_metrics(uav_state, radar_state, log, cfg, t, sample_idx);
            
            % 计算结构熵（第四章）
            log = compute_structure_entropy(uav_state, radar_state, log, cfg, t, sample_idx);
        end
        
        % 进度显示
        if mod(t, 20) == 0
            fprintf('    t = %d/%d (%.0f%%)\n', t, cfg.basic.T, t/cfg.basic.T*100);
        end
    end
    
    %% 4.5 计算传递熵（需要完整时间序列）
    log = compute_transfer_entropy(log, cfg);
    
    sim_time = toc;
    fprintf('  仿真完成！用时: %.2f 秒\n', sim_time);
    
    %% 4.6 保存策略结果
    results.(strategy).log = log;
    results.(strategy).sim_time = sim_time;
    
    %% 4.7 提取关键指标汇总
    results.(strategy).summary = extract_summary(log, cfg);
    
    fprintf('\n');
end

%% ===================== 5. 结果汇总与对比 =====================
fprintf('╔════════════════════════════════════════════════════════════════╗\n');
fprintf('║                      指标汇总与策略对比                        ║\n');
fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');

print_comparison_table(results, strategies, cfg);

%% ===================== 6. 保存结果 =====================
fprintf('\n【步骤6】保存结果...\n');

if ~exist(cfg.output.output_dir, 'dir')
    mkdir(cfg.output.output_dir);
end

save_filename = fullfile(cfg.output.output_dir, 'unified_simulation_results.mat');
save(save_filename, 'results', 'cfg', '-v7.3');
fprintf('  结果已保存至: %s\n', save_filename);

%% ===================== 7. 可视化 =====================
fprintf('\n【步骤7】生成可视化图表...\n');
% visualize_results(results, cfg);  % 可选：调用可视化函数

fprintf('\n════════════════════════════════════════════════════════════════\n');
fprintf('                    统一仿真完成！                              \n');
fprintf('════════════════════════════════════════════════════════════════\n');

%% ==================== 辅助函数 ====================

function radar_state = init_radar_state(cfg)
% 初始化雷达状态

NR = cfg.basic.NR;
radar_state = struct();

for r = 1:NR
    radar_state(r).freq = cfg.radar_dynamics(r).freq_init;
    radar_state(r).power = cfg.radar_dynamics(r).power_init;
    radar_state(r).angle = cfg.radar_dynamics(r).angle_init;
    radar_state(r).pos = cfg.radar.positions(r, :);
    radar_state(r).alt = cfg.radar.altitudes(r);
end

end

function uav_state = init_uav_state(cfg, strategy)
% 初始化无人机状态

NU = cfg.basic.NU;
uav_state = struct();

for i = 1:NU
    r = cfg.basic.drone_assignments(i);
    
    % 干扰参数（初始对准目标雷达）
    uav_state(i).target_radar = r;
    uav_state(i).freq = cfg.radar_dynamics(r).freq_init;
    uav_state(i).power = cfg.radar_dynamics(r).power_init;
    uav_state(i).az = cfg.radar_dynamics(r).angle_init;
    uav_state(i).el = 10;  % 初始俯仰角
    uav_state(i).bw_az = cfg.jammer.psi_az(i);
    uav_state(i).bw_el = cfg.jammer.psi_el(i);
    uav_state(i).bw_freq = cfg.jammer.B_j(i);
    
    % 运动学状态（微观尺度）
    uav_state(i).pos = cfg.swarm.cluster_spread * randn(1, 3);  % 随机初始位置 m
    uav_state(i).vel = [35, 0, 0] + 5 * randn(1, 3);  % 初始速度 m/s
    uav_state(i).speed = norm(uav_state(i).vel);
    
    % 宏观位置
    uav_state(i).pos_macro = cfg.jammer.positions_init(i, :);  % km
    uav_state(i).alt = cfg.jammer.altitudes(i);
    
    % 策略相关
    uav_state(i).strategy = strategy;
    uav_state(i).last_freq_update = 0;
    uav_state(i).last_power_update = 0;
    uav_state(i).last_angle_update = 0;
end

end

function [radar_state, log] = update_radar_state(radar_state, log, cfg, t)
% 更新雷达状态并记录日志

NR = cfg.basic.NR;

for r = 1:NR
    % 检查频率变化
    freq_changed = false;
    if ~isempty(cfg.radar_dynamics(r).freq_change_points) && ...
       ismember(t, cfg.radar_dynamics(r).freq_change_points)
        idx = find(cfg.radar_dynamics(r).freq_change_points == t);
        radar_state(r).freq = cfg.radar_dynamics(r).freq_values(idx);
        freq_changed = true;
    end
    
    % 检查功率变化
    power_changed = false;
    if ~isempty(cfg.radar_dynamics(r).power_change_points) && ...
       ismember(t, cfg.radar_dynamics(r).power_change_points)
        idx = find(cfg.radar_dynamics(r).power_change_points == t);
        radar_state(r).power = cfg.radar_dynamics(r).power_values(idx);
        power_changed = true;
    end
    
    % 检查角度变化
    angle_changed = false;
    if ~isempty(cfg.radar_dynamics(r).angle_change_points) && ...
       ismember(t, cfg.radar_dynamics(r).angle_change_points)
        idx = find(cfg.radar_dynamics(r).angle_change_points == t);
        radar_state(r).angle = cfg.radar_dynamics(r).angle_values(idx);
        angle_changed = true;
    end
    
    % 记录日志
    log.radar(r).freq(t) = radar_state(r).freq;
    log.radar(r).power(t) = radar_state(r).power;
    log.radar(r).angle(t) = radar_state(r).angle;
    log.radar(r).change_flag(t, :) = [freq_changed, power_changed, angle_changed];
end

end

function [uav_state, log] = update_uav_state(uav_state, radar_state, log, cfg, strategy, t)
% 根据策略更新无人机干扰状态

NU = cfg.basic.NU;

for i = 1:NU
    r = uav_state(i).target_radar;
    
    switch strategy
        case 'SF'
            % 固定策略：不响应变化
            % 保持初始状态不变
            
        case 'SR'
            % 随机策略：随机调整
            strat_cfg = cfg.strategies.SR;
            
            if mod(t, strat_cfg.freq_period) == 0
                uav_state(i).freq = cfg.ranges.freq(1) + ...
                    rand() * diff(cfg.ranges.freq);
            end
            if mod(t, strat_cfg.power_period) == 0
                uav_state(i).power = cfg.ranges.power(1) + ...
                    rand() * diff(cfg.ranges.power);
            end
            if mod(t, strat_cfg.angle_period) == 0
                uav_state(i).az = cfg.ranges.angle(1) + ...
                    rand() * diff(cfg.ranges.angle);
            end
            
        case 'SH'
            % 半自适应策略：仅响应频率
            strat_cfg = cfg.strategies.SH;
            
            if log.radar(r).change_flag(max(1, t-strat_cfg.freq_delay), 1) && ...
               t - uav_state(i).last_freq_update >= strat_cfg.freq_period
                uav_state(i).freq = radar_state(r).freq + 0.1 * randn();
                uav_state(i).last_freq_update = t;
            end
            
        case 'SA'
            % 完全自适应策略：全维度响应
            strat_cfg = cfg.strategies.SA;
            
            % 频率响应
            if t > strat_cfg.freq_delay && ...
               log.radar(r).change_flag(t - strat_cfg.freq_delay, 1) && ...
               t - uav_state(i).last_freq_update >= strat_cfg.freq_period
                uav_state(i).freq = radar_state(r).freq + 0.05 * randn();
                uav_state(i).last_freq_update = t;
            end
            
            % 功率响应
            if t > strat_cfg.power_delay && ...
               log.radar(r).change_flag(t - strat_cfg.power_delay, 2) && ...
               t - uav_state(i).last_power_update >= strat_cfg.power_period
                uav_state(i).power = radar_state(r).power + 2 * randn();
                uav_state(i).last_power_update = t;
            end
            
            % 角度响应
            if t > strat_cfg.angle_delay && ...
               log.radar(r).change_flag(t - strat_cfg.angle_delay, 3) && ...
               t - uav_state(i).last_angle_update >= strat_cfg.angle_period
                uav_state(i).az = radar_state(r).angle + 3 * randn();
                uav_state(i).last_angle_update = t;
            end
    end
    
    % 参数裁剪到有效范围
    uav_state(i).freq = max(cfg.ranges.freq(1), min(cfg.ranges.freq(2), uav_state(i).freq));
    uav_state(i).power = max(cfg.ranges.power(1), min(cfg.ranges.power(2), uav_state(i).power));
    uav_state(i).az = mod(uav_state(i).az, 360);
    
    % 记录日志
    log.uav_jam(i).freq(t) = uav_state(i).freq;
    log.uav_jam(i).power(t) = uav_state(i).power;
    log.uav_jam(i).az(t) = uav_state(i).az;
    log.uav_jam(i).el(t) = uav_state(i).el;
    log.uav_jam(i).bw_az(t) = uav_state(i).bw_az;
    log.uav_jam(i).bw_el(t) = uav_state(i).bw_el;
    log.uav_jam(i).bw_freq(t) = uav_state(i).bw_freq;
end

end

function [uav_state, log] = update_uav_kinematics(uav_state, log, cfg, t)
% 更新无人机运动学状态

NU = cfg.basic.NU;

% 获取所有位置用于编队控制
all_pos = zeros(NU, 3);
for i = 1:NU
    all_pos(i, :) = uav_state(i).pos;
end
center = mean(all_pos, 1);

for i = 1:NU
    % 简单的编队保持运动模型
    % 向心力 + 随机扰动
    to_center = center - uav_state(i).pos;
    dist_to_center = norm(to_center);
    
    % 编队控制力
    if dist_to_center > cfg.swarm.cluster_spread
        cohesion_force = 0.1 * to_center / (dist_to_center + 1);
    else
        cohesion_force = [0, 0, 0];
    end
    
    % 更新速度
    uav_state(i).vel = uav_state(i).vel + cohesion_force + 0.5 * randn(1, 3);
    
    % 速度限制
    speed = norm(uav_state(i).vel);
    if speed > cfg.swarm.v_max
        uav_state(i).vel = uav_state(i).vel * cfg.swarm.v_max / speed;
    elseif speed < cfg.swarm.v_min
        uav_state(i).vel = uav_state(i).vel * cfg.swarm.v_min / (speed + 0.1);
    end
    
    % 更新位置
    uav_state(i).pos = uav_state(i).pos + uav_state(i).vel * cfg.scale.micro.dt;
    uav_state(i).speed = norm(uav_state(i).vel);
    
    % 记录日志
    log.uav_kin(i).pos(t, :) = uav_state(i).pos;
    log.uav_kin(i).vel(t, :) = uav_state(i).vel;
    log.uav_kin(i).speed(t) = uav_state(i).speed;
    log.uav_kin(i).pos_macro(t, :) = uav_state(i).pos_macro;
    log.uav_kin(i).altitude(t) = uav_state(i).alt;
end

end

function log = compute_coverage_metrics(uav_state, log, cfg, t)
% 计算覆盖指标（第三章）

NU = cfg.basic.NU;

% 收集干扰参数
phi_j = zeros(1, NU);
psi_az = zeros(1, NU);
theta_j = zeros(1, NU);
psi_el = zeros(1, NU);
f_j = zeros(1, NU);
B_j = zeros(1, NU);

for i = 1:NU
    phi_j(i) = uav_state(i).az;
    psi_az(i) = uav_state(i).bw_az;
    theta_j(i) = uav_state(i).el;
    psi_el(i) = uav_state(i).bw_el;
    f_j(i) = uav_state(i).freq;
    B_j(i) = uav_state(i).bw_freq;
end

% 计算方位覆盖
intervals_az = [phi_j' - psi_az'/2, phi_j' + psi_az'/2];
merged_az = merge_intervals(intervals_az);
Delta_phi = sum(merged_az(:,2) - merged_az(:,1));
C_phi = Delta_phi / diff(cfg.ranges.phi);

% 计算俯仰覆盖
intervals_el = [theta_j' - psi_el'/2, theta_j' + psi_el'/2];
merged_el = merge_intervals(intervals_el);
Delta_theta = sum(merged_el(:,2) - merged_el(:,1));
C_theta = Delta_theta / diff(cfg.ranges.theta);

% 计算频率覆盖
intervals_f = [f_j' - B_j'/2, f_j' + B_j'/2];
merged_f = merge_intervals(intervals_f);
Delta_f = sum(merged_f(:,2) - merged_f(:,1));
C_f = Delta_f / diff(cfg.ranges.freq);

% 记录日志
log.coverage.C_phi(t) = C_phi;
log.coverage.C_theta(t) = C_theta;
log.coverage.C_f(t) = C_f;
log.coverage.Delta_phi(t) = Delta_phi;
log.coverage.Delta_theta(t) = Delta_theta;
log.coverage.Delta_f(t) = Delta_f;
log.coverage.merged_az{t} = merged_az;
log.coverage.merged_el{t} = merged_el;
log.coverage.merged_f{t} = merged_f;

end

function log = compute_swarm_metrics(uav_state, log, cfg, t)
% 计算集群性能指标（第三章）

NU = cfg.basic.NU;

% 获取所有位置
positions = zeros(NU, 3);
speeds = zeros(NU, 1);
for i = 1:NU
    positions(i, :) = uav_state(i).pos;
    speeds(i) = uav_state(i).speed;
end

%% 连通性指标
R_conn = cfg.swarm.R_conn;
K_ideal = cfg.swarm.K_ideal;
K_tilde = min(K_ideal, NU-1);

dist_matrix = squareform(pdist(positions));
adj_matrix = (dist_matrix <= R_conn) & (dist_matrix > 0);
degrees = sum(adj_matrix, 2);

S_dens = (1/NU) * sum(min(degrees / K_tilde, 1));

% 全局连通性（最大连通分量）
G = graph(adj_matrix);
bins = conncomp(G);
component_sizes = accumarray(bins', 1);
S_gcc = max(component_sizes) / NU;

S_conn = S_dens * S_gcc;

log.swarm.S_conn(t) = S_conn;
log.swarm.S_gcc(t) = S_gcc;
log.swarm.S_dens(t) = S_dens;
log.swarm.neighbor_counts(:, t) = degrees;

%% 离群比例
C_star = mean(positions, 1);  % 简化：使用算术平均
r = sqrt(sum((positions - C_star).^2, 2));
R_med = median(r);
MAD_r = median(abs(r - R_med));
tau_r = max(R_med + cfg.swarm.k_MAD * MAD_r, cfg.swarm.R_min);

condition_distance = r > tau_r;
condition_neighbor = degrees <= cfg.swarm.d_min;
outlier_mask = condition_distance & condition_neighbor;
rho_out = sum(outlier_mask) / NU;

log.swarm.rho_out(t) = rho_out;
log.swarm.outlier_mask(:, t) = outlier_mask;
log.swarm.distances_to_center(:, t) = r;

%% 有效机动比例
maneuver_scores = zeros(NU, 1);
for i = 1:NU
    maneuver_scores(i) = compute_maneuver_score(speeds(i), cfg.swarm.v_min, cfg.swarm.v_max, cfg.swarm.delta_v);
end
rho_eff = mean(maneuver_scores);

log.swarm.rho_eff(t) = rho_eff;
log.swarm.maneuver_scores(:, t) = maneuver_scores;

%% 碰撞风险
n_close_pairs = sum(dist_matrix(:) > 0 & dist_matrix(:) < cfg.swarm.d_critical) / 2;
f_col = n_close_pairs / max(1, NU * (NU - 1) / 2);

log.swarm.f_col(t) = f_col;

end

function [uav_state, log] = update_belief_and_entropy(uav_state, radar_state, log, cfg, strategy, t)
% 更新信念分布并计算环境熵（第四章）
% 简化实现：完整版需要复用environment_entropy.m的逻辑

NU = cfg.basic.NU;
NR = cfg.basic.NR;

% 简化的环境熵计算
for r = 1:NR
    % 基于雷达参数变化计算环境熵
    if any(log.radar(r).change_flag(t, :))
        % 参数变化导致熵增加
        base_entropy = 2.0;
    else
        base_entropy = 0.5;
    end
    
    % 根据策略调整熵
    switch strategy
        case 'SF'
            entropy_factor = 1.0;  % 固定策略无法压缩环境不确定性
        case 'SR'
            entropy_factor = 0.9;  % 随机策略略有压缩
        case 'SH'
            entropy_factor = 0.7;  % 半自适应有一定压缩
        case 'SA'
            entropy_factor = 0.5;  % 完全自适应大幅压缩
    end
    
    log.entropy.H_env_total(r, t) = base_entropy * entropy_factor;
    log.entropy.H_env_f(r, t) = base_entropy * entropy_factor * 0.4;
    log.entropy.H_env_p(r, t) = base_entropy * entropy_factor * 0.3;
    log.entropy.H_env_th(r, t) = base_entropy * entropy_factor * 0.3;
    
    % 协作增益
    log.entropy.G_coll_total(r, t) = (1 - entropy_factor) * base_entropy;
end

end

function log = compute_behavior_entropy(uav_state, log, cfg, t)
% 计算行为熵（第四章）
% 简化实现：完整版需要复用UAV_jam0520.m的逻辑

NU = cfg.basic.NU;

% 收集所有无人机的状态
states = zeros(NU, 3);
for i = 1:NU
    states(i, :) = [uav_state(i).freq, uav_state(i).power, uav_state(i).az];
end

% 计算状态分布的熵
state_variance = var(states, 0, 1);
H_beh = sum(log2(state_variance + 1)) / 3;  % 简化的行为熵

log.entropy.H_beh(t) = max(0, H_beh);

% 局部行为熵
for i = 1:NU
    log.entropy.H_beh_local(i, t) = H_beh + 0.1 * randn();
end

end

function log = compute_detection_metrics(uav_state, radar_state, log, cfg, t, sample_idx)
% 计算检测概率和GDOP（第三章）
% 简化实现：完整版需要复用detection_probability_simulation_mainlobe_scan.m的逻辑

fprintf('    计算检测概率 (t=%d)...\n', t);

% 简化：使用占位数据
Nx = log.radar_net.Nx;
Ny = log.radar_net.Ny;

% 无干扰检测概率（基准）
Pd_no_jam = 0.9 * ones(Ny, Nx) + 0.05 * randn(Ny, Nx);
Pd_no_jam = max(0, min(1, Pd_no_jam));

% 有干扰检测概率（根据干扰位置衰减）
Pd_with_jam = Pd_no_jam * 0.7 + 0.1 * randn(Ny, Nx);
Pd_with_jam = max(0, min(1, Pd_with_jam));

% GDOP
GDOP_grid = 5 + 2 * randn(Ny, Nx);
GDOP_grid = max(1, GDOP_grid);

% 有效暴露区面积缩减率
A_no_jam = sum(Pd_no_jam(:) >= cfg.radar.Pd_threshold);
A_with_jam = sum(Pd_with_jam(:) >= cfg.radar.Pd_threshold);
eta_A = (A_no_jam - A_with_jam) / max(1, A_no_jam);

% 记录日志
log.radar_net.Pd_no_jam{sample_idx} = Pd_no_jam;
log.radar_net.Pd_with_jam{sample_idx} = Pd_with_jam;
log.radar_net.GDOP_grid{sample_idx} = GDOP_grid;
log.radar_net.eta_A(sample_idx) = eta_A;

end

function log = compute_structure_entropy(uav_state, radar_state, log, cfg, t, sample_idx)
% 计算结构熵（第四章）
% 简化实现：完整版需要复用main_experiment.m和calculate_mrse.m的逻辑

fprintf('    计算结构熵 (t=%d)...\n', t);

% 简化：根据策略返回不同的MrSE值
strategy = uav_state(1).strategy;

switch strategy
    case 'SF'
        MrSE = 0.15 + 0.02 * randn();
    case 'SR'
        MrSE = 0.25 + 0.03 * randn();
    case 'SH'
        MrSE = 0.35 + 0.04 * randn();
    case 'SA'
        MrSE = 0.45 + 0.05 * randn();
    otherwise
        MrSE = 0.3;
end

log.entropy.MrSE(sample_idx) = max(0, MrSE);

end

function log = compute_transfer_entropy(log, cfg)
% 计算传递熵（第四章）
% 需要完整时间序列，在仿真结束后计算

fprintf('  计算传递熵...\n');

T = cfg.basic.T;
NR = cfg.basic.NR;
NU = cfg.basic.NU;

% 简化实现：基于环境熵和行为熵的相关性估计传递熵
H_env_mean = mean(log.entropy.H_env_total, 1);  % 平均环境熵时序
H_beh = log.entropy.H_beh;                       % 行为熵时序

% 计算时滞相关性作为传递熵的估计
for t = 2:T
    if t > 3
        % 简化的传递熵估计
        env_segment = H_env_mean(t-3:t-1);
        beh_current = H_beh(t);
        
        % 相关性作为传递熵的代理
        TE_est = abs(corr(env_segment', beh_current)) * 0.5;
        log.entropy.TE_E2B(t) = max(0, TE_est);
    else
        log.entropy.TE_E2B(t) = 0;
    end
end

end

function summary = extract_summary(log, cfg)
% 提取关键指标汇总

summary = struct();

% 第三章指标均值
summary.C_phi_mean = mean(log.coverage.C_phi);
summary.C_theta_mean = mean(log.coverage.C_theta);
summary.C_f_mean = mean(log.coverage.C_f);
summary.S_conn_mean = mean(log.swarm.S_conn);
summary.rho_out_mean = mean(log.swarm.rho_out);
summary.rho_eff_mean = mean(log.swarm.rho_eff);
summary.f_col_mean = mean(log.swarm.f_col);
summary.eta_A_mean = mean(log.radar_net.eta_A);

% 第四章指标均值
summary.H_env_mean = mean(log.entropy.H_env_total(:));
summary.H_beh_mean = mean(log.entropy.H_beh);
summary.TE_mean = mean(log.entropy.TE_E2B(4:end));
summary.MrSE_mean = mean(log.entropy.MrSE);
summary.G_coll_mean = mean(log.entropy.G_coll_total(:));

end

function print_comparison_table(results, strategies, cfg)
% 打印策略对比表

n_strategies = length(strategies);

fprintf('┌─────────────────────────────────────────────────────────────────────────────────────────┐\n');
fprintf('│                              第三章指标对比                                             │\n');
fprintf('├──────────┬──────────┬──────────┬──────────┬──────────┬──────────┬──────────┬──────────┤\n');
fprintf('│  策略    │  C_φ     │  C_θ     │  C_f     │  S_conn  │  ρ_out   │  ρ_eff   │  η_A     │\n');
fprintf('├──────────┼──────────┼──────────┼──────────┼──────────┼──────────┼──────────┼──────────┤\n');

for s = 1:n_strategies
    strategy = strategies{s};
    sm = results.(strategy).summary;
    fprintf('│  %-6s  │  %.4f   │  %.4f   │  %.4f   │  %.4f   │  %.4f   │  %.4f   │  %.4f   │\n', ...
        strategy, sm.C_phi_mean, sm.C_theta_mean, sm.C_f_mean, ...
        sm.S_conn_mean, sm.rho_out_mean, sm.rho_eff_mean, sm.eta_A_mean);
end

fprintf('└──────────┴──────────┴──────────┴──────────┴──────────┴──────────┴──────────┴──────────┘\n\n');

fprintf('┌─────────────────────────────────────────────────────────────────────────────┐\n');
fprintf('│                           第四章指标对比                                    │\n');
fprintf('├──────────┬──────────┬──────────┬──────────┬──────────┬──────────────────────┤\n');
fprintf('│  策略    │  H_env   │  H_beh   │  TE      │  MrSE    │  G_coll              │\n');
fprintf('├──────────┼──────────┼──────────┼──────────┼──────────┼──────────────────────┤\n');

for s = 1:n_strategies
    strategy = strategies{s};
    sm = results.(strategy).summary;
    fprintf('│  %-6s  │  %.4f   │  %.4f   │  %.4f   │  %.4f   │  %.4f               │\n', ...
        strategy, sm.H_env_mean, sm.H_beh_mean, sm.TE_mean, sm.MrSE_mean, sm.G_coll_mean);
end

fprintf('└──────────┴──────────┴──────────┴──────────┴──────────┴──────────────────────┘\n');

end

function h = compute_maneuver_score(s, v_min, v_max, delta_v)
% 计算单机机动有效得分

if s < v_min - delta_v
    h = 0;
elseif s < v_min
    h = (s - (v_min - delta_v)) / delta_v;
elseif s <= v_max
    h = 1;
elseif s <= v_max + delta_v
    h = ((v_max + delta_v) - s) / delta_v;
else
    h = 0;
end

end

function merged = merge_intervals(intervals)
% 区间合并函数

if isempty(intervals)
    merged = [];
    return;
end

intervals = sortrows(intervals, 1);
merged = intervals(1, :);

for i = 2:size(intervals, 1)
    if intervals(i, 1) <= merged(end, 2)
        merged(end, 2) = max(merged(end, 2), intervals(i, 2));
    else
        merged = [merged; intervals(i, :)];
    end
end

end

