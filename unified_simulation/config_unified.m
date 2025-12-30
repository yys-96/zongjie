%% config_unified.m
% 第五章统一仿真场景配置文件
% 整合第三章（干扰性能+集群性能）与第四章（群智涌现）指标
% 确保一次仿真输出支撑两章指标计算的完整数据集
%
% 作者：电子科技大学硕士学位论文
% 日期：2024

function cfg = config_unified()
%% ===================== 1. 基础场景配置 =====================
% 与第三章、第四章仿真保持一致的核心参数

cfg.basic = struct();
cfg.basic.NR = 3;                           % 雷达数量（与第四章一致）
cfg.basic.NU = 10;                          % 无人机数量（与第四章一致）
cfg.basic.T = 100;                          % 仿真时间步数（与第四章一致）
cfg.basic.rng_seed = 42;                    % 随机种子（确保可复现）

% 无人机-雷达分配关系（与第四章一致）
cfg.basic.drone_assignments = [1,1,1,1, 2,2,2, 3,3,3];

%% ===================== 2. 雷达系统参数 =====================
% 复用第三章detection_probability_simulation_mainlobe_scan.m的参数

cfg.radar = struct();

% 雷达部署位置（三角形组网，与第三章一致）
cfg.radar.positions = [
    0,   30;    % R1: 正北方
   -30, -29;    % R2: 左下方
    30, -29     % R3: 右下方
];  % 单位：km
cfg.radar.altitudes = [0; 0; 0];  % 雷达高度 km

% 雷达发射参数
cfg.radar.P_t = [100, 100, 100];            % 发射功率 kW
cfg.radar.G_t_dB = [35, 35, 35];            % 发射增益 dB
cfg.radar.G_r_max_dB = [35, 35, 35];        % 接收最大增益 dB
cfg.radar.lambda = [0.1, 0.1, 0.1];         % 波长 m
cfg.radar.L_s_dB = [10, 10, 10];            % 系统损耗 dB

% 天线方向图参数
cfg.radar.theta_3dB_deg = 3;                % 3dB波束宽度 °
cfg.radar.sidelobe_level = 0.05;            % 旁瓣电平

% 接收机参数
cfg.radar.B = [2e6, 2e6, 2e6];              % 带宽 Hz
cfg.radar.Fn_dB = [4, 4, 4];                % 噪声系数 dB

% 检测参数
cfg.radar.P_fa = 1e-6;                      % 虚警概率
cfg.radar.Pd_threshold = 0.9;               % 检测概率门限

%% ===================== 3. 雷达参数变化点 =====================
% 复用第四章environment_entropy.m的雷达动态参数

cfg.radar_dynamics = struct();

% 雷达1参数变化
cfg.radar_dynamics(1).freq_init = 9;        % 初始频率 GHz
cfg.radar_dynamics(1).power_init = 45;      % 初始功率 dBm
cfg.radar_dynamics(1).angle_init = 100;     % 初始角度 °
cfg.radar_dynamics(1).freq_change_points = [25, 50, 75];
cfg.radar_dynamics(1).freq_values = [11, 8.5, 11.5];
cfg.radar_dynamics(1).power_change_points = [30, 60];
cfg.radar_dynamics(1).power_values = [70, 30];
cfg.radar_dynamics(1).angle_change_points = 30:30:cfg.basic.T;
cfg.radar_dynamics(1).angle_values = max(20, 100 - (1:length(30:30:cfg.basic.T)) * 20);

% 雷达2参数变化
cfg.radar_dynamics(2).freq_init = 10;
cfg.radar_dynamics(2).power_init = 40;
cfg.radar_dynamics(2).angle_init = 120;
cfg.radar_dynamics(2).freq_change_points = [40, 80];
cfg.radar_dynamics(2).freq_values = [9.5, 10.5];
cfg.radar_dynamics(2).power_change_points = [35, 70];
cfg.radar_dynamics(2).power_values = [50, 35];
cfg.radar_dynamics(2).angle_change_points = [];
cfg.radar_dynamics(2).angle_values = [];

% 雷达3参数变化
cfg.radar_dynamics(3).freq_init = 9;
cfg.radar_dynamics(3).power_init = 50;
cfg.radar_dynamics(3).angle_init = 90;
cfg.radar_dynamics(3).freq_change_points = [30, 60];
cfg.radar_dynamics(3).freq_values = [8, 9.8];
cfg.radar_dynamics(3).power_change_points = [45, 75];
cfg.radar_dynamics(3).power_values = [40, 55];
cfg.radar_dynamics(3).angle_change_points = [50];
cfg.radar_dynamics(3).angle_values = [60];

%% ===================== 4. 无人机/干扰机参数 =====================

cfg.jammer = struct();

% 干扰机部署（与第三章detection_area_reduction_analysis.m一致）
cfg.jammer.positions_init = [
    120, 140;   % J1
    130, 130;   % J2
    140, 145;   % J3
    150, 135;   % J4
    125, 120;   % J5
    145, 125;   % J6
    160, 130;   % J7
    135, 115;   % J8
    155, 120;   % J9
    165, 140    % J10
];  % 单位：km
cfg.jammer.altitudes = ones(10, 1) * 5;     % 飞行高度 km

% 干扰参数
cfg.jammer.P_J = ones(1, 10) * 100;         % 干扰功率 W
cfg.jammer.G_j_dB = ones(1, 10) * 3;        % 干扰天线增益 dB
cfg.jammer.L_J_dB = 3;                      % 干扰链路损耗 dB

% 干扰波束参数（与第三章untitled3.m一致）
cfg.jammer.psi_az = [20, 18, 22, 16, 20, 18, 20, 18, 16, 22];  % 方位波束宽度 °
cfg.jammer.psi_el = [6, 8, 7, 9, 6, 8, 7, 8, 9, 6];            % 俯仰波束宽度 °
cfg.jammer.B_j = [0.6, 0.5, 0.8, 0.6, 0.7, 0.5, 0.6, 0.7, 0.5, 0.8];  % 干扰带宽 GHz

%% ===================== 5. 参数范围（用于熵计算离散化）=====================

cfg.ranges = struct();
cfg.ranges.freq = [8, 12];                  % 频率范围 GHz
cfg.ranges.power = [20, 80];                % 功率范围 dBm
cfg.ranges.angle = [0, 180];                % 角度范围 °
cfg.ranges.phi = [0, 360];                  % 方位覆盖范围 °
cfg.ranges.theta = [0, 30];                 % 俯仰覆盖范围 °

%% ===================== 6. 集群运动学参数 =====================
% 用于集群性能指标（离群比例、连通性、碰撞风险、机动比例）

cfg.swarm = struct();

% 连通性参数（与第三章multi_scenario_comparison_3d.m一致）
cfg.swarm.R_conn = 150;                     % 局部连通半径 m
cfg.swarm.K_ideal = 4;                      % 期望邻居数

% 离群比例参数（与第三章outlier_ratio_simulation.m一致）
cfg.swarm.k_MAD = 2.5;                      % MAD倍数系数
cfg.swarm.R_min = 50;                       % 绝对距离底限 m
cfg.swarm.d_min = 1;                        % 最小邻居数阈值

% 有效机动参数（与第三章maneuver_ratio_simulation.m一致）
cfg.swarm.v_min = 20;                       % 最小有效速度 m/s
cfg.swarm.v_max = 50;                       % 最大有效速度 m/s
cfg.swarm.delta_v = 5;                      % 缓冲带宽度 m/s

% 碰撞风险参数
cfg.swarm.d_safe = 20;                      % 安全距离 m
cfg.swarm.d_critical = 10;                  % 临界碰撞距离 m

% 编队初始参数
cfg.swarm.cluster_spread = 50;              % 编队扩散半径 m
cfg.swarm.formation_type = 'distributed';   % 编队类型

%% ===================== 7. 仿真空间尺度 =====================
% 双尺度模型：宏观（km级，用于雷达指标）+ 微观（m级，用于集群指标）

cfg.scale = struct();

% 宏观尺度（雷达探测）
cfg.scale.macro.x_range = [-300, 300];      % km
cfg.scale.macro.y_range = [-300, 300];      % km
cfg.scale.macro.grid_res = 2;               % km

% 微观尺度（集群运动）
cfg.scale.micro.range = 500;                % m（集群活动范围）
cfg.scale.micro.dt = 1;                     % s（控制步长）

%% ===================== 8. 策略配置 =====================
% 四种策略（与第四章一致）

cfg.strategies = struct();
cfg.strategies.names = {'SF', 'SR', 'SH', 'SA'};
cfg.strategies.descriptions = {
    'SF: 固定策略 - 不响应环境变化',
    'SR: 随机策略 - 高熵但不适应环境',
    'SH: 半自适应策略 - 仅响应频率变化',
    'SA: 完全自适应策略 - 全维度响应'
};

% 策略响应延迟参数（与第四章TE_main.m一致）
cfg.strategies.SF.enabled = false;          % 固定策略不响应

cfg.strategies.SR.freq_delay = 1;
cfg.strategies.SR.freq_period = 3;
cfg.strategies.SR.power_delay = 3;
cfg.strategies.SR.power_period = 3;
cfg.strategies.SR.angle_delay = 2;
cfg.strategies.SR.angle_period = 3;

cfg.strategies.SH.freq_delay = 1;
cfg.strategies.SH.freq_period = 3;
cfg.strategies.SH.respond_freq_only = true;

cfg.strategies.SA.freq_delay = 1;
cfg.strategies.SA.freq_period = 2;
cfg.strategies.SA.power_delay = 3;
cfg.strategies.SA.power_period = 3;
cfg.strategies.SA.angle_delay = 2;
cfg.strategies.SA.angle_period = 3;

%% ===================== 9. 熵计算参数 =====================

cfg.entropy = struct();

% 离散化粒度（与第四章environment_entropy.m一致）
cfg.entropy.n_bins_freq = 100;
cfg.entropy.n_bins_power = 100;
cfg.entropy.n_bins_angle = 100;

% 遗忘因子
cfg.entropy.beta = 0.02;

% 传递熵参数（与第四章TE_main.m一致）
cfg.entropy.tau_range = [1, 2, 3, 4];       % 时滞扫描范围
cfg.entropy.tau_mode = 'group_mean';

%% ===================== 10. 结构熵参数 =====================
% 与SECLAUDEv5的main_experiment.m一致

cfg.mrse = struct();
cfg.mrse.n_targets_base = 30;               % 基础真实目标数
cfg.mrse.n_relations = 3;                   % 关系层数（空间/运动/信号）
cfg.mrse.sigma_space = 150;                 % 空间关系阈值
cfg.mrse.sigma_kin = 20;                    % 运动关系阈值
cfg.mrse.sigma_sig = 0.25;                  % 信号关系阈值

%% ===================== 11. 输出配置 =====================

cfg.output = struct();
cfg.output.save_mat = true;
cfg.output.save_fig = true;
cfg.output.export_png = true;
cfg.output.output_dir = './results/';
cfg.output.fig_dpi = 300;

end

