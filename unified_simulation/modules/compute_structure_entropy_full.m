%% compute_structure_entropy_full.m
% 完整版结构熵计算模块
% 整合第四章 SECLAUDEv5：
%   - main_experiment.m
%   - calculate_mrse.m
%   - generate_radar_graph_paired.m
%
% 指标：
%   MrSE - 多关系结构熵（Multi-Relational Structure Entropy）

function sim_log = compute_structure_entropy_full(uav_state, radar_state, sim_log, cfg, t, sample_idx)
%% 参数
NR = cfg.basic.NR;
NU = cfg.basic.NU;

n_targets = cfg.mrse.n_targets_base;    % 基础真实目标数
n_relations = cfg.mrse.n_relations;      % 关系层数

sigma_space = cfg.mrse.sigma_space;      % 空间关系阈值
sigma_kin = cfg.mrse.sigma_kin;          % 运动关系阈值
sigma_sig = cfg.mrse.sigma_sig;          % 信号关系阈值

fprintf('    [MrSE] 计算结构熵 (t=%d, sample=%d)...\n', t, sample_idx);

%% 1. 获取当前策略
strategy = uav_state(1).strategy;

%% 2. 模拟雷达点迹生成
% 根据策略生成不同的点迹集
[point_cloud, n_false] = generate_point_cloud(strategy, n_targets, NU, cfg);

N = size(point_cloud, 1);  % 总点迹数

fprintf('    [MrSE] 点迹数: %d (真实: %d, 虚假: %d)\n', N, n_targets, n_false);

%% 3. 构建多关系邻接张量
AdjTensor = zeros(N, N, n_relations);

% 3.1 空间关系层
pos = point_cloud(:, 1:2);  % 位置 [x, y]
dist_matrix = squareform(pdist(pos));

for i = 1:N
    for j = i+1:N
        w = exp(-dist_matrix(i,j)^2 / (2 * sigma_space^2));
        if w > 0.1  % 阈值过滤
            AdjTensor(i, j, 1) = w;
            AdjTensor(j, i, 1) = w;
        end
    end
end

% 3.2 运动关系层
vel = point_cloud(:, 3:4);  % 速度 [vx, vy]
for i = 1:N
    for j = i+1:N
        vel_diff = norm(vel(i,:) - vel(j,:));
        w = exp(-vel_diff^2 / (2 * sigma_kin^2));
        if w > 0.1
            AdjTensor(i, j, 2) = w;
            AdjTensor(j, i, 2) = w;
        end
    end
end

% 3.3 信号关系层
sig = point_cloud(:, 5);  % 信号特征
for i = 1:N
    for j = i+1:N
        sig_diff = abs(sig(i) - sig(j));
        w = exp(-sig_diff^2 / (2 * sigma_sig^2));
        if w > 0.1
            AdjTensor(i, j, 3) = w;
            AdjTensor(j, i, 3) = w;
        end
    end
end

%% 4. 计算MrSE
MrSE = calculate_mrse(AdjTensor);

%% 5. 记录日志
sim_log.entropy.MrSE(sample_idx) = MrSE;

% 保存点迹（可选）
for r = 1:NR
    sim_log.detections.point_clouds{r, sample_idx} = point_cloud;
end

fprintf('    [MrSE] 完成: MrSE = %.4f\n', MrSE);

end

%% ==================== 点迹生成函数 ====================

function [point_cloud, n_false] = generate_point_cloud(strategy, n_targets, n_jammers, cfg)
% 根据干扰策略生成雷达点迹
%
% 策略效果:
%   SF (固定) - 无干扰，高一致性点迹
%   SR (随机) - 噪声压制，少量虚假目标
%   SH (半自适应) - 简单欺骗，拖靶效应
%   SA (完全自适应) - 智能欺骗，大量虚假目标

%% 生成真实目标
% 位置：随机分布
pos_real = randn(n_targets, 2) * 100;

% 速度：基本一致（编队目标）
base_vel = [30, 10];
vel_real = repmat(base_vel, n_targets, 1) + randn(n_targets, 2) * 2;

% 信号特征：接近
sig_real = 0.5 + randn(n_targets, 1) * 0.1;

%% 根据策略生成虚假目标
switch strategy
    case 'SF'
        % 固定策略：无干扰效果
        n_false = 0;
        pos_false = [];
        vel_false = [];
        sig_false = [];
        
    case 'SR'
        % 随机策略：噪声压制，40%虚假目标
        n_false = round(n_targets * 0.4);
        
        % 虚假目标分散
        pos_false = randn(n_false, 2) * 200;
        
        % 速度随机
        vel_false = randn(n_false, 2) * 30;
        
        % 信号特征随机
        sig_false = rand(n_false, 1);
        
    case 'SH'
        % 半自适应：简单欺骗（拖靶）
        n_false = round(n_targets * 1.2);
        
        % 拖靶：在真实目标附近生成影子
        base_idx = randi(n_targets, n_false, 1);
        offset = [50 + randn(n_false, 1) * 10, randn(n_false, 1) * 20];
        pos_false = pos_real(base_idx, :) + offset;
        
        % 速度相近但有偏差
        vel_false = vel_real(base_idx, :) + randn(n_false, 2) * 5;
        
        % 信号特征相似
        sig_false = sig_real(base_idx) + randn(n_false, 1) * 0.15;
        
    case 'SA'
        % 完全自适应：智能协同欺骗
        n_false = round(n_targets * 2.0);
        
        % 生成虚假编队（模拟真实编队结构）
        n_clusters = 3;
        cluster_centers = randn(n_clusters, 2) * 150;
        cluster_assigns = randi(n_clusters, n_false, 1);
        
        pos_false = zeros(n_false, 2);
        for i = 1:n_false
            c = cluster_assigns(i);
            pos_false(i, :) = cluster_centers(c, :) + randn(1, 2) * 30;
        end
        
        % 速度模拟编队
        vel_false = repmat(base_vel, n_false, 1) + randn(n_false, 2) * 5;
        
        % 信号特征模拟
        sig_false = 0.5 + randn(n_false, 1) * 0.12;
        
    otherwise
        n_false = 0;
        pos_false = [];
        vel_false = [];
        sig_false = [];
end

%% 合并点迹
if n_false > 0
    point_cloud = [
        pos_real, vel_real, sig_real;
        pos_false, vel_false, sig_false
    ];
else
    point_cloud = [pos_real, vel_real, sig_real];
end

% 添加观测噪声
point_cloud(:, 1:2) = point_cloud(:, 1:2) + randn(size(point_cloud, 1), 2) * 5;
point_cloud(:, 3:4) = point_cloud(:, 3:4) + randn(size(point_cloud, 1), 2) * 1;
point_cloud(:, 5) = point_cloud(:, 5) + randn(size(point_cloud, 1), 1) * 0.05;

end

%% ==================== MrSE计算函数 ====================

function MrSE = calculate_mrse(AdjTensor)
% 计算多关系结构熵
%
% 输入:
%   AdjTensor - [N x N x R] 多关系邻接张量
%
% 输出:
%   MrSE - 多关系结构熵

[N, ~, R] = size(AdjTensor);

if N == 0
    MrSE = 0;
    return;
end

%% 1. 融合多关系图
% 加权平均（可调整权重）
weights = ones(1, R) / R;

A_fused = zeros(N, N);
for r = 1:R
    A_fused = A_fused + weights(r) * AdjTensor(:, :, r);
end

%% 2. 计算度矩阵
degrees = sum(A_fused, 2);
total_degree = sum(degrees);

if total_degree < 1e-10
    MrSE = log2(N);  % 完全断开，最大熵
    return;
end

%% 3. 图划分（使用谱聚类简化）
% 计算拉普拉斯矩阵
D = diag(degrees);
L = D - A_fused;

% 归一化拉普拉斯
D_inv_sqrt = diag(1 ./ (sqrt(degrees) + 1e-10));
L_norm = D_inv_sqrt * L * D_inv_sqrt;

% 特征分解
try
    [V, D_eig] = eig(L_norm);
    eigenvalues = diag(D_eig);
    [~, idx] = sort(eigenvalues);
    
    % 使用第二小特征向量进行二分
    fiedler = V(:, idx(2));
    partition = fiedler > median(fiedler);
catch
    % 特征分解失败，使用随机划分
    partition = rand(N, 1) > 0.5;
end

%% 4. 计算结构熵
% 使用二维结构熵公式
% H = sum_i (g_i / vol(G)) * log2(vol(G) / vol(C_i)) + (d_i / vol(G)) * log2(vol(C_i) / d_i)

% 划分为两个社区
communities = {find(partition), find(~partition)};
n_communities = 2;

H = 0;
vol_G = total_degree;

for c = 1:n_communities
    nodes_c = communities{c};
    if isempty(nodes_c)
        continue;
    end
    
    % 社区内部体积
    vol_C = sum(degrees(nodes_c));
    
    if vol_C < 1e-10
        continue;
    end
    
    % 割边（社区边界边的权重）
    g_c = 0;
    for i = nodes_c'
        for j = 1:N
            if ~ismember(j, nodes_c)
                g_c = g_c + A_fused(i, j);
            end
        end
    end
    
    % 结构熵贡献
    if g_c > 0 && vol_G > 0 && vol_C > 0
        H = H + (g_c / vol_G) * log2(vol_G / vol_C);
    end
    
    for i = nodes_c'
        d_i = degrees(i);
        if d_i > 0 && vol_C > 0
            H = H + (d_i / vol_G) * log2(vol_C / d_i);
        end
    end
end

%% 5. 多关系修正
% 考虑各层关系的差异性
relation_entropies = zeros(1, R);
for r = 1:R
    A_r = AdjTensor(:, :, r);
    deg_r = sum(A_r, 2);
    vol_r = sum(deg_r);
    
    if vol_r > 0
        p_r = deg_r / vol_r;
        p_r = p_r(p_r > 0);
        relation_entropies(r) = -sum(p_r .* log2(p_r));
    end
end

% 加权平均
MrSE = H + 0.1 * mean(relation_entropies);
MrSE = max(0, MrSE);

end

