%% main_unified_simulation_v2.m
% 第五章统一仿真主程序（完整版）
% 
% 功能：
%   在统一的仿真底座上同时产出第三章和第四章全部指标
%   支持四种策略（SF/SR/SH/SA）对比评估
%
% 版本: V2 - 调用完整版计算模块
%
% 指标覆盖：
%   第三章 - 干扰性能指标：C_phi, C_theta, C_f, P_d, GDOP, eta_A
%   第三章 - 集群性能指标：S_conn, rho_out, rho_eff, f_col
%   第四章 - 群智涌现指标：H_env, H_beh, TE, MrSE, G_coll
%
% 作者：电子科技大学硕士学位论文
% 日期：2024

clear; clc; close all;

%% 添加模块路径
addpath('modules');

fprintf('╔════════════════════════════════════════════════════════════════╗\n');
fprintf('║   第五章 无人机蜂群干扰装备作战效能评估 - 统一仿真平台 V2     ║\n');
fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');

%% ===================== 1. 加载配置 =====================
fprintf('【步骤1】加载统一配置...\n');
cfg = config_unified();
fprintf('  ✓ 配置加载完成\n');
fprintf('  雷达数: %d, 无人机数: %d, 时间步数: %d\n\n', ...
    cfg.basic.NR, cfg.basic.NU, cfg.basic.T);

%% ===================== 2. 设置随机种子 =====================
rng(cfg.basic.rng_seed);
fprintf('【步骤2】设置随机种子: %d\n\n', cfg.basic.rng_seed);

%% ===================== 3. 策略循环 =====================
strategies = cfg.strategies.names;
n_strategies = length(strategies);

% 存储各策略的结果
results = struct();
for s = 1:n_strategies
    results.(strategies{s}) = struct();
end

fprintf('【步骤3】开始策略对比仿真\n');
fprintf('  策略数量: %d\n', n_strategies);
fprintf('  时间步数: %d\n\n', cfg.basic.T);

for s = 1:n_strategies
    strategy = strategies{s};
    fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
    fprintf('【策略 %d/%d】%s - %s\n', s, n_strategies, strategy, cfg.strategies.descriptions{s});
    fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
    
    %% 3.1 初始化日志闭包
    log = init_log_closure(cfg);
    
    %% 3.2 初始化雷达状态
    radar_state = init_radar_state(cfg);
    
    %% 3.3 初始化无人机状态（根据策略）
    uav_state = init_uav_state(cfg, strategy);
    
    %% 3.4 主仿真循环
    fprintf('  开始仿真循环...\n');
    tic;
    
    for t = 1:cfg.basic.T
        %% 3.4.1 更新雷达参数
        [radar_state, log] = update_radar_state(radar_state, log, cfg, t);
        
        %% 3.4.2 更新无人机状态（根据策略响应雷达变化）
        [uav_state, log] = update_uav_state(uav_state, radar_state, log, cfg, strategy, t);
        
        %% 3.4.3 更新无人机运动学
        [uav_state, log] = update_uav_kinematics(uav_state, log, cfg, t);
        
        %% 3.4.4 计算覆盖指标（第三章）- 完整版
        log = compute_coverage_full(uav_state, log, cfg, t);
        
        %% 3.4.5 计算集群性能指标（第三章）- 完整版
        log = compute_swarm_full(uav_state, log, cfg, t);
        
        %% 3.4.6 更新信念分布并计算环境熵（第四章）- 完整版
        [uav_state, log] = compute_entropy_full(uav_state, radar_state, log, cfg, strategy, t);
        
        %% 3.4.7 在采样时刻计算宏观指标
        if ismember(t, log.radar_net.sample_times)
            sample_idx = find(log.radar_net.sample_times == t);
            
            % 计算检测概率和GDOP（第三章）- 完整版
            log = compute_detection_full(uav_state, radar_state, log, cfg, t, sample_idx);
            
            % 计算结构熵（第四章）- 完整版
            log = compute_structure_entropy_full(uav_state, radar_state, log, cfg, t, sample_idx);
        end
        
        % 进度显示
        if mod(t, 25) == 0
            fprintf('    t = %d/%d (%.0f%%)\n', t, cfg.basic.T, t/cfg.basic.T*100);
        end
    end
    
    %% 3.5 计算传递熵（需要完整时间序列）- 完整版
    log = compute_transfer_entropy_full(log, cfg);
    
    sim_time = toc;
    fprintf('  仿真完成！用时: %.2f 秒\n', sim_time);
    
    %% 3.6 保存策略结果
    results.(strategy).log = log;
    results.(strategy).sim_time = sim_time;
    
    %% 3.7 提取关键指标汇总
    results.(strategy).summary = extract_summary(log, cfg);
    
    fprintf('\n');
end

%% ===================== 4. 结果汇总与对比 =====================
fprintf('╔════════════════════════════════════════════════════════════════╗\n');
fprintf('║                      指标汇总与策略对比                        ║\n');
fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');

print_comparison_table(results, strategies, cfg);

%% ===================== 5. 保存结果 =====================
fprintf('\n【步骤5】保存结果...\n');

if ~exist(cfg.output.output_dir, 'dir')
    mkdir(cfg.output.output_dir);
end

timestamp = datestr(now, 'yyyymmdd_HHMMSS');
save_filename = fullfile(cfg.output.output_dir, ['unified_simulation_results_', timestamp, '.mat']);
save(save_filename, 'results', 'cfg', '-v7.3');
fprintf('  结果已保存至: %s\n', save_filename);

%% ===================== 6. 可视化 =====================
fprintf('\n【步骤6】生成可视化图表...\n');
visualize_results(results, strategies, cfg);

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
    uav_state(i).pos = cfg.swarm.cluster_spread * randn(1, 3);
    uav_state(i).vel = [35, 0, 0] + 5 * randn(1, 3);
    uav_state(i).speed = norm(uav_state(i).vel);
    
    % 宏观位置
    uav_state(i).pos_macro = cfg.jammer.positions_init(i, :);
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
            
        case 'SR'
            % 随机策略：随机调整
            strat_cfg = cfg.strategies.SR;
            
            if mod(t, strat_cfg.freq_period) == 0
                uav_state(i).freq = cfg.ranges.freq(1) + rand() * diff(cfg.ranges.freq);
            end
            if mod(t, strat_cfg.power_period) == 0
                uav_state(i).power = cfg.ranges.power(1) + rand() * diff(cfg.ranges.power);
            end
            if mod(t, strat_cfg.angle_period) == 0
                uav_state(i).az = rand() * 360;
            end
            
        case 'SH'
            % 半自适应策略：仅响应频率
            strat_cfg = cfg.strategies.SH;
            
            if t > strat_cfg.freq_delay && ...
               log.radar(r).change_flag(t - strat_cfg.freq_delay, 1) && ...
               t - uav_state(i).last_freq_update >= strat_cfg.freq_period
                uav_state(i).freq = radar_state(r).freq + 0.1 * randn();
                uav_state(i).last_freq_update = t;
            end
            
        case 'SA'
            % 完全自适应策略：全维度响应
            strat_cfg = cfg.strategies.SA;
            
            % 频率响应
            if t > strat_cfg.freq_delay && ...
               log.radar(r).change_flag(max(1, t - strat_cfg.freq_delay), 1) && ...
               t - uav_state(i).last_freq_update >= strat_cfg.freq_period
                uav_state(i).freq = radar_state(r).freq + 0.05 * randn();
                uav_state(i).last_freq_update = t;
            end
            
            % 功率响应
            if t > strat_cfg.power_delay && ...
               log.radar(r).change_flag(max(1, t - strat_cfg.power_delay), 2) && ...
               t - uav_state(i).last_power_update >= strat_cfg.power_period
                uav_state(i).power = radar_state(r).power + 2 * randn();
                uav_state(i).last_power_update = t;
            end
            
            % 角度响应
            if t > strat_cfg.angle_delay && ...
               log.radar(r).change_flag(max(1, t - strat_cfg.angle_delay), 3) && ...
               t - uav_state(i).last_angle_update >= strat_cfg.angle_period
                uav_state(i).az = radar_state(r).angle + 3 * randn();
                uav_state(i).last_angle_update = t;
            end
    end
    
    % 参数裁剪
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

% 获取所有位置
all_pos = zeros(NU, 3);
for i = 1:NU
    all_pos(i, :) = uav_state(i).pos;
end
center = mean(all_pos, 1);

for i = 1:NU
    % 编队保持运动模型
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
summary.TE_mean = mean(log.entropy.TE_E2B(5:end));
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

function visualize_results(results, strategies, cfg)
% 生成可视化图表

n_strategies = length(strategies);
T = cfg.basic.T;
colors = {'b', 'r', 'g', 'm'};

%% 图1: 第三章指标时序对比
figure('Position', [100, 100, 1400, 800]);

subplot(2, 3, 1);
hold on;
for s = 1:n_strategies
    plot(1:T, results.(strategies{s}).log.coverage.C_phi, colors{s}, 'LineWidth', 1.5);
end
xlabel('时间步'); ylabel('C_\phi');
title('方位覆盖系数'); legend(strategies); grid on;

subplot(2, 3, 2);
hold on;
for s = 1:n_strategies
    plot(1:T, results.(strategies{s}).log.swarm.S_conn, colors{s}, 'LineWidth', 1.5);
end
xlabel('时间步'); ylabel('S_{conn}');
title('综合连通性'); legend(strategies); grid on;

subplot(2, 3, 3);
hold on;
for s = 1:n_strategies
    plot(1:T, results.(strategies{s}).log.swarm.rho_out, colors{s}, 'LineWidth', 1.5);
end
xlabel('时间步'); ylabel('\rho_{out}');
title('离群比例'); legend(strategies); grid on;

subplot(2, 3, 4);
hold on;
for s = 1:n_strategies
    plot(1:T, results.(strategies{s}).log.swarm.rho_eff, colors{s}, 'LineWidth', 1.5);
end
xlabel('时间步'); ylabel('\rho_{eff}');
title('有效机动比例'); legend(strategies); grid on;

subplot(2, 3, 5);
hold on;
for s = 1:n_strategies
    sample_times = results.(strategies{s}).log.radar_net.sample_times;
    eta_A = results.(strategies{s}).log.radar_net.eta_A;
    plot(sample_times, eta_A, [colors{s}, 'o-'], 'LineWidth', 1.5, 'MarkerSize', 8);
end
xlabel('时间步'); ylabel('\eta_A');
title('有效暴露区缩减率'); legend(strategies); grid on;

subplot(2, 3, 6);
hold on;
for s = 1:n_strategies
    plot(1:T, results.(strategies{s}).log.swarm.f_col, colors{s}, 'LineWidth', 1.5);
end
xlabel('时间步'); ylabel('f_{col}');
title('碰撞频率'); legend(strategies); grid on;

sgtitle('第三章指标时序对比');

%% 图2: 第四章指标时序对比
figure('Position', [150, 150, 1400, 600]);

subplot(2, 3, 1);
hold on;
for s = 1:n_strategies
    H_env = mean(results.(strategies{s}).log.entropy.H_env_total, 1);
    plot(1:T, H_env, colors{s}, 'LineWidth', 1.5);
end
xlabel('时间步'); ylabel('H_{env}');
title('环境熵'); legend(strategies); grid on;

subplot(2, 3, 2);
hold on;
for s = 1:n_strategies
    plot(1:T, results.(strategies{s}).log.entropy.H_beh, colors{s}, 'LineWidth', 1.5);
end
xlabel('时间步'); ylabel('H_{beh}');
title('行为熵'); legend(strategies); grid on;

subplot(2, 3, 3);
hold on;
for s = 1:n_strategies
    plot(1:T, results.(strategies{s}).log.entropy.TE_E2B, colors{s}, 'LineWidth', 1.5);
end
xlabel('时间步'); ylabel('TE_{E\rightarrow B}');
title('传递熵'); legend(strategies); grid on;

subplot(2, 3, 4);
hold on;
for s = 1:n_strategies
    sample_times = results.(strategies{s}).log.entropy.MrSE_times;
    MrSE = results.(strategies{s}).log.entropy.MrSE;
    plot(sample_times, MrSE, [colors{s}, 'o-'], 'LineWidth', 1.5, 'MarkerSize', 8);
end
xlabel('时间步'); ylabel('MrSE');
title('结构熵'); legend(strategies); grid on;

subplot(2, 3, 5);
hold on;
for s = 1:n_strategies
    G_coll = mean(results.(strategies{s}).log.entropy.G_coll_total, 1);
    plot(1:T, G_coll, colors{s}, 'LineWidth', 1.5);
end
xlabel('时间步'); ylabel('G_{coll}');
title('协作增益'); legend(strategies); grid on;

subplot(2, 3, 6);
% 雷达柱状图汇总
data = zeros(n_strategies, 5);
for s = 1:n_strategies
    sm = results.(strategies{s}).summary;
    data(s, :) = [sm.H_env_mean, sm.H_beh_mean, sm.TE_mean, sm.MrSE_mean, sm.G_coll_mean];
end
bar(data);
set(gca, 'XTickLabel', strategies);
legend({'H_{env}', 'H_{beh}', 'TE', 'MrSE', 'G_{coll}'});
title('第四章指标均值对比'); grid on;

sgtitle('第四章指标时序对比');

%% 保存图表
if cfg.output.save_fig
    if ~exist(cfg.output.output_dir, 'dir')
        mkdir(cfg.output.output_dir);
    end
    saveas(gcf, fullfile(cfg.output.output_dir, 'chapter4_metrics.fig'));
    saveas(gcf, fullfile(cfg.output.output_dir, 'chapter4_metrics.png'));
    fprintf('  图表已保存\n');
end

end

