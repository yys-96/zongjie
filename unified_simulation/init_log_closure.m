%% init_log_closure.m
% 初始化统一日志闭包（Log Closure）结构
% 满足"一次仿真，两章复用"的数据需求
%
% 日志结构设计原则：
%   1. 统一时间轴：所有数据按相同时间步记录
%   2. 统一对象定义：雷达、无人机、目标的状态变量统一
%   3. 完整闭包：覆盖第三章+第四章全部指标的输入需求
%
% 作者：电子科技大学硕士学位论文

function log = init_log_closure(cfg)
%% 输入参数
NR = cfg.basic.NR;              % 雷达数量
NU = cfg.basic.NU;              % 无人机数量
T = cfg.basic.T;                % 时间步数

fprintf('初始化统一日志闭包结构...\n');
fprintf('  雷达数量: %d, 无人机数量: %d, 时间步数: %d\n', NR, NU, T);

%% ===================== 1. 雷达态势日志 =====================
% 支撑：第四章环境熵 H_env，第三章干扰效能计算
%
% 日志字段：
%   freq(t)     - 工作频率 GHz
%   power(t)    - 发射功率 dBm
%   angle(t)    - 波束指向 °
%   mode(t)     - 工作模式编码
%   change_flag(t) - 参数变化标志 [freq, power, angle]

log.radar = struct();
for r = 1:NR
    log.radar(r).freq = zeros(1, T);
    log.radar(r).power = zeros(1, T);
    log.radar(r).angle = zeros(1, T);
    log.radar(r).mode = zeros(1, T);
    log.radar(r).change_flag = zeros(T, 3);  % [freq_changed, power_changed, angle_changed]
end

%% ===================== 2. 无人机干扰行为日志 =====================
% 支撑：第四章行为熵 H_beh、传递熵 TE
%       第三章覆盖系数 C_phi, C_theta, C_f
%
% 日志字段：
%   freq(t)     - 干扰频率 GHz
%   power(t)    - 干扰功率 dBm
%   az(t)       - 方位指向 °
%   el(t)       - 俯仰指向 °
%   bw_az(t)    - 方位波束宽度 °
%   bw_el(t)    - 俯仰波束宽度 °
%   bw_freq(t)  - 频率带宽 GHz
%   state_code(t) - 离散状态编码（用于行为熵计算）

log.uav_jam = struct();
for i = 1:NU
    log.uav_jam(i).target_radar = cfg.basic.drone_assignments(i);
    log.uav_jam(i).freq = zeros(1, T);
    log.uav_jam(i).power = zeros(1, T);
    log.uav_jam(i).az = zeros(1, T);
    log.uav_jam(i).el = zeros(1, T);
    log.uav_jam(i).bw_az = zeros(1, T);
    log.uav_jam(i).bw_el = zeros(1, T);
    log.uav_jam(i).bw_freq = zeros(1, T);
    log.uav_jam(i).state_code = zeros(1, T);
end

%% ===================== 3. 无人机运动学日志 =====================
% 支撑：第三章集群性能指标
%       离群率 rho_out, 连通性 S_conn, 碰撞风险 f_col, 有效机动比例 rho_eff
%
% 日志字段：
%   pos(t, :)   - 位置 [x, y, z] m（微观尺度）
%   vel(t, :)   - 速度 [vx, vy, vz] m/s
%   speed(t)    - 速度模长 m/s
%   pos_macro(t, :) - 位置 [x, y] km（宏观尺度，用于雷达计算）

log.uav_kin = struct();
for i = 1:NU
    log.uav_kin(i).pos = zeros(T, 3);           % 微观位置 m
    log.uav_kin(i).vel = zeros(T, 3);           % 速度 m/s
    log.uav_kin(i).speed = zeros(1, T);         % 速度模长 m/s
    log.uav_kin(i).pos_macro = zeros(T, 2);     % 宏观位置 km
    log.uav_kin(i).altitude = zeros(1, T);      % 飞行高度 km
end

%% ===================== 4. 无人机信念日志 =====================
% 支撑：第四章协作熵减增益 G_coll
%
% 日志字段：
%   b_freq{t}   - 频率信念分布
%   b_power{t}  - 功率信念分布
%   b_angle{t}  - 角度信念分布

log.uav_belief = struct();
n_bins = [cfg.entropy.n_bins_freq, cfg.entropy.n_bins_power, cfg.entropy.n_bins_angle];
for i = 1:NU
    log.uav_belief(i).b_freq = cell(1, T);
    log.uav_belief(i).b_power = cell(1, T);
    log.uav_belief(i).b_angle = cell(1, T);
    
    % 初始化为均匀分布
    for t = 1:T
        log.uav_belief(i).b_freq{t} = ones(1, n_bins(1)) / n_bins(1);
        log.uav_belief(i).b_power{t} = ones(1, n_bins(2)) / n_bins(2);
        log.uav_belief(i).b_angle{t} = ones(1, n_bins(3)) / n_bins(3);
    end
end

%% ===================== 5. 雷达网宏观效能日志 =====================
% 支撑：第三章检测概率 P_d, GDOP, 有效暴露区 eta_A
%
% 日志字段：
%   Pd_grid{t}      - 检测概率网格分布
%   GDOP_grid{t}    - GDOP网格分布
%   eta_A(t)        - 有效暴露区面积缩减率
%   Pd_no_jam{t}    - 无干扰检测概率
%   Pd_with_jam{t}  - 有干扰检测概率

% 预计算网格尺寸
x_grid = cfg.scale.macro.x_range(1):cfg.scale.macro.grid_res:cfg.scale.macro.x_range(2);
y_grid = cfg.scale.macro.y_range(1):cfg.scale.macro.grid_res:cfg.scale.macro.y_range(2);
Nx = length(x_grid);
Ny = length(y_grid);

log.radar_net = struct();
log.radar_net.x_grid = x_grid;
log.radar_net.y_grid = y_grid;
log.radar_net.Nx = Nx;
log.radar_net.Ny = Ny;

% 时序效能数据（关键时刻采样，避免存储过大）
log.radar_net.sample_times = [1, 25, 50, 75, 100];  % 采样时刻
n_samples = length(log.radar_net.sample_times);
log.radar_net.Pd_no_jam = cell(1, n_samples);
log.radar_net.Pd_with_jam = cell(1, n_samples);
log.radar_net.GDOP_grid = cell(1, n_samples);
log.radar_net.eta_A = zeros(1, n_samples);

%% ===================== 6. 覆盖指标日志 =====================
% 支撑：第三章覆盖系数 C_phi, C_theta, C_f
%
% 日志字段：
%   C_phi(t)        - 方位覆盖系数
%   C_theta(t)      - 俯仰覆盖系数
%   C_f(t)          - 频率覆盖系数
%   merged_az{t}    - 合并后的方位覆盖区间
%   merged_el{t}    - 合并后的俯仰覆盖区间
%   merged_f{t}     - 合并后的频率覆盖区间

log.coverage = struct();
log.coverage.C_phi = zeros(1, T);
log.coverage.C_theta = zeros(1, T);
log.coverage.C_f = zeros(1, T);
log.coverage.Delta_phi = zeros(1, T);
log.coverage.Delta_theta = zeros(1, T);
log.coverage.Delta_f = zeros(1, T);
log.coverage.merged_az = cell(1, T);
log.coverage.merged_el = cell(1, T);
log.coverage.merged_f = cell(1, T);

%% ===================== 7. 集群性能日志 =====================
% 支撑：第三章集群性能指标
%
% 日志字段：
%   S_conn(t)       - 综合连通性
%   S_gcc(t)        - 全局连通性
%   S_dens(t)       - 局部连通密度
%   rho_out(t)      - 离群比例
%   rho_eff(t)      - 有效机动比例
%   f_col(t)        - 碰撞频率

log.swarm = struct();
log.swarm.S_conn = zeros(1, T);
log.swarm.S_gcc = zeros(1, T);
log.swarm.S_dens = zeros(1, T);
log.swarm.rho_out = zeros(1, T);
log.swarm.rho_eff = zeros(1, T);
log.swarm.f_col = zeros(1, T);

% 详细数据
log.swarm.outlier_mask = zeros(NU, T);          % 离群标记
log.swarm.maneuver_scores = zeros(NU, T);       % 机动得分
log.swarm.neighbor_counts = zeros(NU, T);       % 邻居数
log.swarm.distances_to_center = zeros(NU, T);   % 到中心距离

%% ===================== 8. 第四章熵指标日志 =====================
% 支撑：环境熵、行为熵、传递熵、结构熵

log.entropy = struct();

% 环境熵（按雷达分）
log.entropy.H_env_f = zeros(NR, T);             % 频率维度环境熵
log.entropy.H_env_p = zeros(NR, T);             % 功率维度环境熵
log.entropy.H_env_th = zeros(NR, T);            % 角度维度环境熵
log.entropy.H_env_total = zeros(NR, T);         % 总环境熵

% 协作熵减增益
log.entropy.G_coll_f = zeros(NR, T);
log.entropy.G_coll_p = zeros(NR, T);
log.entropy.G_coll_th = zeros(NR, T);
log.entropy.G_coll_total = zeros(NR, T);

% 行为熵
log.entropy.H_beh = zeros(1, T);                % 群体行为熵
log.entropy.H_beh_local = zeros(NU, T);         % 局部行为熵

% 传递熵
log.entropy.TE_E2B = zeros(1, T);               % 环境→行为传递熵

% 结构熵（采样计算）
log.entropy.MrSE = zeros(1, n_samples);         % 多关系结构熵
log.entropy.MrSE_times = log.radar_net.sample_times;

%% ===================== 9. 有效干扰扇区日志 =====================
% 支撑：第三章有效干扰扇区 Omega_wc

log.sector = struct();
log.sector.Omega_wc = cell(NR, T);              % 各雷达的有效干扰扇区
log.sector.total_sector_angle = zeros(NR, T);   % 总干扰扇区角度

%% ===================== 10. 雷达点迹日志 =====================
% 支撑：第四章结构熵 MrSE
% 按采样时刻记录，避免存储过大

log.detections = struct();
log.detections.sample_times = log.radar_net.sample_times;
log.detections.point_clouds = cell(NR, n_samples);  % 点迹集合
log.detections.track_tables = cell(NR, n_samples);  % 航迹表

%% ===================== 11. 元数据 =====================

log.meta = struct();
log.meta.created_time = datestr(now);
log.meta.config = cfg;
log.meta.version = '1.0';
log.meta.description = '第五章统一仿真日志闭包';

fprintf('日志闭包初始化完成！\n');
fprintf('  日志结构包含 11 个主要模块\n');
fprintf('  支撑第三章指标: 覆盖系数、检测概率、GDOP、暴露区、集群性能\n');
fprintf('  支撑第四章指标: 环境熵、行为熵、传递熵、结构熵\n');

end

