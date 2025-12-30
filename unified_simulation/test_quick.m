%% test_quick.m
% 快速测试脚本 - 验证统一仿真框架是否正常工作
%
% 使用简化参数快速运行，验证各模块调用正确

clear; clc; close all;

fprintf('╔════════════════════════════════════════════════════════════════╗\n');
fprintf('║              快速测试 - 统一仿真框架验证                       ║\n');
fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');

%% 添加路径
addpath('modules');

%% 1. 测试配置加载
fprintf('【测试1】配置加载...\n');
try
    cfg = config_unified();
    fprintf('  ✓ 配置加载成功\n');
    fprintf('    雷达数: %d\n', cfg.basic.NR);
    fprintf('    无人机数: %d\n', cfg.basic.NU);
    fprintf('    时间步数: %d\n', cfg.basic.T);
catch ME
    fprintf('  ✗ 配置加载失败: %s\n', ME.message);
    return;
end

%% 2. 测试日志初始化
fprintf('\n【测试2】日志闭包初始化...\n');
try
    log = init_log_closure(cfg);
    fprintf('  ✓ 日志初始化成功\n');
    fprintf('    雷达日志字段: freq, power, angle, change_flag\n');
    fprintf('    无人机日志字段: %d 个字段\n', length(fieldnames(log.uav_jam(1))));
catch ME
    fprintf('  ✗ 日志初始化失败: %s\n', ME.message);
    return;
end

%% 3. 测试单步仿真
fprintf('\n【测试3】单步仿真测试...\n');
try
    % 初始化状态
    NR = cfg.basic.NR;
    NU = cfg.basic.NU;
    
    radar_state = struct();
    for r = 1:NR
        radar_state(r).freq = cfg.radar_dynamics(r).freq_init;
        radar_state(r).power = cfg.radar_dynamics(r).power_init;
        radar_state(r).angle = cfg.radar_dynamics(r).angle_init;
        radar_state(r).pos = cfg.radar.positions(r, :);
        radar_state(r).alt = cfg.radar.altitudes(r);
    end
    
    uav_state = struct();
    for i = 1:NU
        r = cfg.basic.drone_assignments(i);
        uav_state(i).target_radar = r;
        uav_state(i).freq = cfg.radar_dynamics(r).freq_init;
        uav_state(i).power = cfg.radar_dynamics(r).power_init;
        uav_state(i).az = cfg.radar_dynamics(r).angle_init;
        uav_state(i).el = 10;
        uav_state(i).bw_az = cfg.jammer.psi_az(i);
        uav_state(i).bw_el = cfg.jammer.psi_el(i);
        uav_state(i).bw_freq = cfg.jammer.B_j(i);
        uav_state(i).pos = cfg.swarm.cluster_spread * randn(1, 3);
        uav_state(i).vel = [35, 0, 0] + 5 * randn(1, 3);
        uav_state(i).speed = norm(uav_state(i).vel);
        uav_state(i).pos_macro = cfg.jammer.positions_init(i, :);
        uav_state(i).alt = cfg.jammer.altitudes(i);
        uav_state(i).strategy = 'SA';
        uav_state(i).last_freq_update = 0;
        uav_state(i).last_power_update = 0;
        uav_state(i).last_angle_update = 0;
    end
    
    fprintf('  ✓ 状态初始化成功\n');
catch ME
    fprintf('  ✗ 状态初始化失败: %s\n', ME.message);
    return;
end

%% 4. 测试各计算模块
fprintf('\n【测试4】计算模块测试...\n');

% 4.1 覆盖指标
fprintf('  4.1 覆盖指标计算...\n');
try
    t = 1;
    sim_log = compute_coverage_full(uav_state, log, cfg, t);
    log = sim_log;  % 更新log
    fprintf('    ✓ C_phi = %.4f, C_theta = %.4f, C_f = %.4f\n', ...
        log.coverage.C_phi(t), log.coverage.C_theta(t), log.coverage.C_f(t));
catch ME
    fprintf('    ✗ 失败: %s\n', ME.message);
end

% 4.2 集群性能
fprintf('  4.2 集群性能指标计算...\n');
try
    sim_log = compute_swarm_full(uav_state, log, cfg, t);
    log = sim_log;
    fprintf('    ✓ S_conn = %.4f, rho_out = %.4f, rho_eff = %.4f\n', ...
        log.swarm.S_conn(t), log.swarm.rho_out(t), log.swarm.rho_eff(t));
catch ME
    fprintf('    ✗ 失败: %s\n', ME.message);
end

% 4.3 环境熵和行为熵
fprintf('  4.3 熵指标计算...\n');
try
    strategy = 'SA';
    % 先填充雷达日志
    log.radar(1).freq(t) = radar_state(1).freq;
    log.radar(1).power(t) = radar_state(1).power;
    log.radar(1).angle(t) = radar_state(1).angle;
    log.radar(1).change_flag(t, :) = [0, 0, 0];
    log.radar(2).freq(t) = radar_state(2).freq;
    log.radar(2).power(t) = radar_state(2).power;
    log.radar(2).angle(t) = radar_state(2).angle;
    log.radar(2).change_flag(t, :) = [0, 0, 0];
    log.radar(3).freq(t) = radar_state(3).freq;
    log.radar(3).power(t) = radar_state(3).power;
    log.radar(3).angle(t) = radar_state(3).angle;
    log.radar(3).change_flag(t, :) = [0, 0, 0];
    
    [uav_state, sim_log] = compute_entropy_full(uav_state, radar_state, log, cfg, strategy, t);
    log = sim_log;
    fprintf('    ✓ H_env = %.4f, H_beh = %.4f\n', ...
        mean(log.entropy.H_env_total(:, t)), log.entropy.H_beh(t));
catch ME
    fprintf('    ✗ 失败: %s\n', ME.message);
end

% 4.4 检测概率
fprintf('  4.4 检测概率计算...\n');
try
    sample_idx = 1;
    sim_log = compute_detection_full(uav_state, radar_state, log, cfg, t, sample_idx);
    log = sim_log;
    fprintf('    ✓ eta_A = %.4f\n', log.radar_net.eta_A(sample_idx));
catch ME
    fprintf('    ✗ 失败: %s\n', ME.message);
end

% 4.5 结构熵
fprintf('  4.5 结构熵计算...\n');
try
    sim_log = compute_structure_entropy_full(uav_state, radar_state, log, cfg, t, sample_idx);
    log = sim_log;
    fprintf('    ✓ MrSE = %.4f\n', log.entropy.MrSE(sample_idx));
catch ME
    fprintf('    ✗ 失败: %s\n', ME.message);
end

%% 5. 简化仿真循环测试（减少时间步数）
fprintf('\n【测试5】简化仿真循环 (T=20)...\n');
try
    % 临时修改时间步数
    cfg_test = cfg;
    cfg_test.basic.T = 20;
    cfg_test.output.output_dir = './test_results/';
    
    log_test = init_log_closure(cfg_test);
    
    % 重新初始化
    for r = 1:NR
        radar_state(r).freq = cfg_test.radar_dynamics(r).freq_init;
        radar_state(r).power = cfg_test.radar_dynamics(r).power_init;
        radar_state(r).angle = cfg_test.radar_dynamics(r).angle_init;
    end
    
    for i = 1:NU
        r = cfg_test.basic.drone_assignments(i);
        uav_state(i).freq = cfg_test.radar_dynamics(r).freq_init;
        uav_state(i).power = cfg_test.radar_dynamics(r).power_init;
        uav_state(i).az = cfg_test.radar_dynamics(r).angle_init;
        uav_state(i).pos = cfg_test.swarm.cluster_spread * randn(1, 3);
        uav_state(i).vel = [35, 0, 0] + 5 * randn(1, 3);
        uav_state(i).speed = norm(uav_state(i).vel);
    end
    
    tic;
    for t = 1:cfg_test.basic.T
        % 更新雷达日志
        for r = 1:NR
            log_test.radar(r).freq(t) = radar_state(r).freq;
            log_test.radar(r).power(t) = radar_state(r).power;
            log_test.radar(r).angle(t) = radar_state(r).angle;
            log_test.radar(r).change_flag(t, :) = [0, 0, 0];
        end
        
        % 更新无人机日志
        for i = 1:NU
            log_test.uav_jam(i).freq(t) = uav_state(i).freq;
            log_test.uav_jam(i).power(t) = uav_state(i).power;
            log_test.uav_jam(i).az(t) = uav_state(i).az;
        end
        
        % 计算指标
        sim_log_test = compute_coverage_full(uav_state, log_test, cfg_test, t);
        log_test = sim_log_test;
        sim_log_test = compute_swarm_full(uav_state, log_test, cfg_test, t);
        log_test = sim_log_test;
        [uav_state, sim_log_test] = compute_entropy_full(uav_state, radar_state, log_test, cfg_test, 'SA', t);
        log_test = sim_log_test;
        
        % 简单运动更新
        for i = 1:NU
            uav_state(i).pos = uav_state(i).pos + uav_state(i).vel * 0.1;
            uav_state(i).vel = uav_state(i).vel + 0.5 * randn(1, 3);
            uav_state(i).speed = norm(uav_state(i).vel);
        end
    end
    loop_time = toc;
    
    fprintf('  ✓ 仿真循环完成，用时 %.2f 秒\n', loop_time);
    fprintf('    平均每步: %.4f 秒\n', loop_time / cfg_test.basic.T);
    
    % 显示结果统计
    fprintf('\n  结果统计:\n');
    fprintf('    C_phi 均值: %.4f\n', mean(log_test.coverage.C_phi));
    fprintf('    S_conn 均值: %.4f\n', mean(log_test.swarm.S_conn));
    fprintf('    H_env 均值: %.4f\n', mean(log_test.entropy.H_env_total(:)));
    fprintf('    H_beh 均值: %.4f\n', mean(log_test.entropy.H_beh));
    
catch ME
    fprintf('  ✗ 仿真循环失败: %s\n', ME.message);
    fprintf('    位置: %s 行 %d\n', ME.stack(1).name, ME.stack(1).line);
end

%% 测试总结
fprintf('\n╔════════════════════════════════════════════════════════════════╗\n');
fprintf('║                      测试完成                                  ║\n');
fprintf('╚════════════════════════════════════════════════════════════════╝\n');
fprintf('\n如果所有测试都显示 ✓，说明框架可以正常运行。\n');
fprintf('接下来可以运行 main_unified_simulation_v2.m 进行完整仿真。\n');

