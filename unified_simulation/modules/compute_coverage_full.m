%% compute_coverage_full.m
% 完整版覆盖指标计算模块
% 基于第三章 untitled3.m 整合
%
% 指标：
%   C_phi   - 方位覆盖系数
%   C_theta - 俯仰覆盖系数
%   C_f     - 频率覆盖系数

function sim_log = compute_coverage_full(uav_state, sim_log, cfg, t)
%% 输入参数
NU = cfg.basic.NU;

%% 1. 收集干扰参数
phi_j = zeros(1, NU);      % 方位指向 °
psi_az = zeros(1, NU);     % 方位波束宽度 °
theta_j = zeros(1, NU);    % 俯仰指向 °
psi_el = zeros(1, NU);     % 俯仰波束宽度 °
f_j = zeros(1, NU);        % 干扰频率 GHz
B_j = zeros(1, NU);        % 频率带宽 GHz

for i = 1:NU
    phi_j(i) = uav_state(i).az;
    psi_az(i) = uav_state(i).bw_az;
    theta_j(i) = uav_state(i).el;
    psi_el(i) = uav_state(i).bw_el;
    f_j(i) = uav_state(i).freq;
    B_j(i) = uav_state(i).bw_freq;
end

%% 2. 方位覆盖计算
% 各干扰机覆盖区间
intervals_az = zeros(NU, 2);
for i = 1:NU
    az_min = phi_j(i) - psi_az(i)/2;
    az_max = phi_j(i) + psi_az(i)/2;
    intervals_az(i, :) = [az_min, az_max];
end

% 区间合并
merged_az = merge_intervals_wrap(intervals_az, [0, 360]);
Delta_phi = sum(merged_az(:,2) - merged_az(:,1));
C_phi = min(1, Delta_phi / 360);

%% 3. 俯仰覆盖计算
% 俯仰有效范围 [0, 30°]
theta_range = diff(cfg.ranges.theta);

intervals_el = zeros(NU, 2);
for i = 1:NU
    el_min = max(0, theta_j(i) - psi_el(i)/2);
    el_max = min(30, theta_j(i) + psi_el(i)/2);
    intervals_el(i, :) = [el_min, el_max];
end

merged_el = merge_intervals(intervals_el);
Delta_theta = sum(merged_el(:,2) - merged_el(:,1));
C_theta = min(1, Delta_theta / theta_range);

%% 4. 频率覆盖计算
% 频率有效范围 [8, 12] GHz
f_range = diff(cfg.ranges.freq);

intervals_f = zeros(NU, 2);
for i = 1:NU
    f_min = max(cfg.ranges.freq(1), f_j(i) - B_j(i)/2);
    f_max = min(cfg.ranges.freq(2), f_j(i) + B_j(i)/2);
    intervals_f(i, :) = [f_min, f_max];
end

merged_f = merge_intervals(intervals_f);
Delta_f = sum(merged_f(:,2) - merged_f(:,1));
C_f = min(1, Delta_f / f_range);

%% 5. 记录日志
sim_log.coverage.C_phi(t) = C_phi;
sim_log.coverage.C_theta(t) = C_theta;
sim_log.coverage.C_f(t) = C_f;
sim_log.coverage.Delta_phi(t) = Delta_phi;
sim_log.coverage.Delta_theta(t) = Delta_theta;
sim_log.coverage.Delta_f(t) = Delta_f;
sim_log.coverage.merged_az{t} = merged_az;
sim_log.coverage.merged_el{t} = merged_el;
sim_log.coverage.merged_f{t} = merged_f;

end

%% ==================== 辅助函数 ====================

function merged = merge_intervals(intervals)
% 普通区间合并

if isempty(intervals)
    merged = [];
    return;
end

% 移除无效区间
valid = intervals(:,2) > intervals(:,1);
intervals = intervals(valid, :);

if isempty(intervals)
    merged = [];
    return;
end

% 按起始位置排序
intervals = sortrows(intervals, 1);
merged = intervals(1, :);

for i = 2:size(intervals, 1)
    if intervals(i, 1) <= merged(end, 2)
        merged(end, 2) = max(merged(end, 2), intervals(i, 2));
    else
        merged = [merged; intervals(i, :)]; %#ok<AGROW>
    end
end

end

function merged = merge_intervals_wrap(intervals, wrap_range)
% 环形区间合并（用于方位角0-360°循环）

if isempty(intervals)
    merged = [];
    return;
end

wrap_min = wrap_range(1);
wrap_max = wrap_range(2);
wrap_len = wrap_max - wrap_min;

% 将跨越边界的区间拆分
expanded = [];
for i = 1:size(intervals, 1)
    a = intervals(i, 1);
    b = intervals(i, 2);
    
    % 标准化到 [0, 360)
    while a < wrap_min
        a = a + wrap_len;
        b = b + wrap_len;
    end
    while a >= wrap_max
        a = a - wrap_len;
        b = b - wrap_len;
    end
    
    if b > wrap_max
        % 跨越边界，拆分为两个区间
        expanded = [expanded; a, wrap_max]; %#ok<AGROW>
        expanded = [expanded; wrap_min, b - wrap_len]; %#ok<AGROW>
    else
        expanded = [expanded; a, b]; %#ok<AGROW>
    end
end

% 普通合并
merged = merge_intervals(expanded);

end

