%% compute_swarm_full.m
% 完整版集群性能指标计算模块
% 整合第三章以下仿真：
%   - multi_scenario_comparison_3d.m  → S_conn, S_gcc, S_dens
%   - outlier_ratio_simulation.m      → rho_out
%   - maneuver_ratio_simulation.m     → rho_eff
%   - collision_frequency_sim.m       → f_col
%
% 指标：
%   S_conn  - 综合连通性
%   S_gcc   - 全局连通性（最大连通分量比例）
%   S_dens  - 局部连通密度
%   rho_out - 离群比例
%   rho_eff - 有效机动比例
%   f_col   - 碰撞频率

function sim_log = compute_swarm_full(uav_state, sim_log, cfg, t)
%% 输入参数
NU = cfg.basic.NU;

%% 1. 获取所有无人机的位置和速度
positions = zeros(NU, 3);   % 位置 m
speeds = zeros(NU, 1);      % 速度模长 m/s
velocities = zeros(NU, 3);  % 速度向量 m/s

for i = 1:NU
    positions(i, :) = uav_state(i).pos;
    speeds(i) = uav_state(i).speed;
    velocities(i, :) = uav_state(i).vel;
end

%% 2. 计算距离矩阵
dist_matrix = squareform(pdist(positions));

%% 3. 连通性指标 (multi_scenario_comparison_3d.m)
R_conn = cfg.swarm.R_conn;      % 连通半径 m
K_ideal = cfg.swarm.K_ideal;    % 期望邻居数
K_tilde = min(K_ideal, NU-1);

% 邻接矩阵
adj_matrix = (dist_matrix <= R_conn) & (dist_matrix > 0);

% 各节点度数
degrees = sum(adj_matrix, 2);

% 局部连通密度 S_dens
% 公式: S_dens = (1/N) * sum(min(k_i / K_tilde, 1))
S_dens = (1/NU) * sum(min(degrees / K_tilde, 1));

% 全局连通性 S_gcc（最大连通分量比例）
G = graph(adj_matrix);
bins = conncomp(G);
component_sizes = accumarray(bins', 1);
S_gcc = max(component_sizes) / NU;

% 综合连通性
S_conn = S_dens * S_gcc;

%% 4. 离群比例 rho_out (outlier_ratio_simulation.m)
% 使用几何中值作为编队中心
% 简化：使用算术平均
C_star = mean(positions, 1);

% 到中心的距离
r = sqrt(sum((positions - C_star).^2, 2));

% 计算自适应阈值
R_med = median(r);
MAD_r = median(abs(r - R_med));

% 动态阈值
k_MAD = cfg.swarm.k_MAD;        % MAD倍数
R_min = cfg.swarm.R_min;        % 绝对距离底限
d_min = cfg.swarm.d_min;        % 最小邻居数阈值

tau_r = max(R_med + k_MAD * MAD_r, R_min);

% 离群条件1：距离超阈值
condition_distance = r > tau_r;

% 离群条件2：邻居数不足
condition_neighbor = degrees <= d_min;

% 联合判定（两条件同时满足）
outlier_mask = condition_distance & condition_neighbor;
rho_out = sum(outlier_mask) / NU;

%% 5. 有效机动比例 rho_eff (maneuver_ratio_simulation.m)
v_min = cfg.swarm.v_min;        % 最小有效速度
v_max = cfg.swarm.v_max;        % 最大有效速度
delta_v = cfg.swarm.delta_v;    % 缓冲带宽度

% 计算各机机动有效得分
maneuver_scores = zeros(NU, 1);
for i = 1:NU
    s = speeds(i);
    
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
    
    maneuver_scores(i) = h;
end

rho_eff = mean(maneuver_scores);

%% 6. 碰撞频率 f_col (collision_frequency_sim.m)
d_critical = cfg.swarm.d_critical;  % 临界碰撞距离

% 统计距离小于临界值的无人机对数
close_pairs = (dist_matrix > 0) & (dist_matrix < d_critical);
n_close_pairs = sum(close_pairs(:)) / 2;  % 对称矩阵除以2

% 碰撞频率：危险对数 / 总对数
total_pairs = NU * (NU - 1) / 2;
f_col = n_close_pairs / max(1, total_pairs);

%% 7. 记录日志
sim_log.swarm.S_conn(t) = S_conn;
sim_log.swarm.S_gcc(t) = S_gcc;
sim_log.swarm.S_dens(t) = S_dens;
sim_log.swarm.rho_out(t) = rho_out;
sim_log.swarm.rho_eff(t) = rho_eff;
sim_log.swarm.f_col(t) = f_col;

% 详细数据
sim_log.swarm.outlier_mask(:, t) = outlier_mask;
sim_log.swarm.maneuver_scores(:, t) = maneuver_scores;
sim_log.swarm.neighbor_counts(:, t) = degrees;
sim_log.swarm.distances_to_center(:, t) = r;

end

