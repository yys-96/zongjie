%% compute_detection_full.m
% 完整版检测概率和GDOP计算模块
% 整合第三章：
%   - detection_probability_simulation_mainlobe_scan.m → P_d, GDOP
%   - detection_area_reduction_analysis.m → eta_A
%
% 指标：
%   P_d     - 检测概率网格
%   GDOP    - 几何精度因子网格
%   eta_A   - 有效暴露区面积缩减率

function sim_log = compute_detection_full(uav_state, radar_state, sim_log, cfg, t, sample_idx)
%% 参数
NR = cfg.basic.NR;
NU = cfg.basic.NU;

fprintf('    [Detection] 计算检测概率 (t=%d, sample=%d)...\n', t, sample_idx);

%% 1. 提取网格
x_grid = sim_log.radar_net.x_grid;
y_grid = sim_log.radar_net.y_grid;
Nx = length(x_grid);
Ny = length(y_grid);

[X, Y] = meshgrid(x_grid, y_grid);

%% 2. 雷达参数（从配置和当前状态获取）
radar_pos = cfg.radar.positions;        % [NR x 2] km
P_t = cfg.radar.P_t;                    % kW
G_t_dB = cfg.radar.G_t_dB;              % dB
G_r_max_dB = cfg.radar.G_r_max_dB;      % dB
lambda = cfg.radar.lambda;              % m
L_s_dB = cfg.radar.L_s_dB;              % dB
B = cfg.radar.B;                        % Hz
Fn_dB = cfg.radar.Fn_dB;                % dB
P_fa = cfg.radar.P_fa;

% 转换为线性值
G_t = 10.^(G_t_dB / 10);
G_r_max = 10.^(G_r_max_dB / 10);
L_s = 10.^(L_s_dB / 10);
Fn = 10.^(Fn_dB / 10);

% 天线方向图参数
theta_3dB = cfg.radar.theta_3dB_deg * pi / 180;
sidelobe = cfg.radar.sidelobe_level;

% 目标RCS (假设固定)
sigma_target = 1;  % m^2

% 玻尔兹曼常数
k_B = 1.38e-23;
T0 = 290;  % K

%% 3. 干扰机参数
jammer_pos = zeros(NU, 2);
P_J = zeros(1, NU);
G_j = zeros(1, NU);
jam_freq = zeros(1, NU);

for i = 1:NU
    jammer_pos(i, :) = uav_state(i).pos_macro;
    P_J(i) = cfg.jammer.P_J(i);
    G_j(i) = 10^(cfg.jammer.G_j_dB(i) / 10);
    jam_freq(i) = uav_state(i).freq;
end

L_J = 10^(cfg.jammer.L_J_dB / 10);

%% 4. 计算无干扰检测概率
Pd_no_jam = zeros(Ny, Nx);
SNR_grid = zeros(Ny, Nx, NR);

for r = 1:NR
    rx = radar_pos(r, 1);
    ry = radar_pos(r, 2);
    
    % 到网格各点的距离 (km → m)
    R = sqrt((X - rx).^2 + (Y - ry).^2) * 1e3;
    R = max(R, 1e3);  % 最小1km避免除零
    
    % 接收功率 (雷达方程)
    P_r = (P_t(r) * 1e3 * G_t(r) * G_r_max(r) * lambda(r)^2 * sigma_target) ./ ...
          ((4*pi)^3 * R.^4 * L_s(r));
    
    % 噪声功率
    N = k_B * T0 * B(r) * Fn(r);
    
    % SNR
    SNR = P_r / N;
    SNR_grid(:,:,r) = SNR;
end

% 融合多雷达检测概率 (使用最大SNR)
SNR_max = max(SNR_grid, [], 3);

% Swerling-0目标检测概率
% 使用简化公式: Pd = Q(sqrt(2*SNR), sqrt(-2*ln(Pfa)))
threshold = sqrt(-2 * log(P_fa));
for i = 1:Ny
    for j = 1:Nx
        snr = SNR_max(i,j);
        if snr > 0
            Pd_no_jam(i,j) = marcum_q(1, sqrt(2*snr), threshold);
        else
            Pd_no_jam(i,j) = 0;
        end
    end
end

%% 5. 计算有干扰检测概率
Pd_with_jam = zeros(Ny, Nx);
JNR_grid = zeros(Ny, Nx);

for r = 1:NR
    rx = radar_pos(r, 1);
    ry = radar_pos(r, 2);
    radar_freq = radar_state(r).freq;
    
    % 计算各干扰机对该雷达的干扰功率
    J_total = zeros(Ny, Nx);
    
    for i = 1:NU
        jx = jammer_pos(i, 1);
        jy = jammer_pos(i, 2);
        
        % 干扰机到雷达的距离
        R_jr = sqrt((rx - jx)^2 + (ry - jy)^2) * 1e3;
        R_jr = max(R_jr, 1e3);
        
        % 频率匹配系数（高斯衰减）
        freq_diff = abs(jam_freq(i) - radar_freq);
        bw = uav_state(i).bw_freq;
        freq_match = exp(-0.5 * (freq_diff / (bw/2))^2);
        
        % 干扰接收功率
        P_jam = (P_J(i) * G_j(i) * G_r_max(r) * lambda(r)^2) / ...
                ((4*pi)^2 * R_jr^2 * L_J);
        
        % 考虑频率匹配
        J_total = J_total + P_jam * freq_match;
    end
    
    % 噪声功率
    N = k_B * T0 * B(r) * Fn(r);
    
    % 有干扰时的等效噪声
    N_eff = N + J_total;
    
    % 有干扰时的SNR
    R_target = sqrt((X - rx).^2 + (Y - ry).^2) * 1e3;
    R_target = max(R_target, 1e3);
    
    P_r = (P_t(r) * 1e3 * G_t(r) * G_r_max(r) * lambda(r)^2 * sigma_target) ./ ...
          ((4*pi)^3 * R_target.^4 * L_s(r));
    
    SNR_jam = P_r ./ N_eff;
    
    % 更新JNR网格
    JNR_grid = JNR_grid + J_total / N;
end

% 有干扰检测概率
SNR_with_jam = SNR_max ./ (1 + JNR_grid/NR);  % 简化近似

for i = 1:Ny
    for j = 1:Nx
        snr = SNR_with_jam(i,j);
        if snr > 0
            Pd_with_jam(i,j) = marcum_q(1, sqrt(2*snr), threshold);
        else
            Pd_with_jam(i,j) = 0;
        end
    end
end

%% 6. 计算GDOP
GDOP_grid = zeros(Ny, Nx);
Pd_threshold = cfg.radar.Pd_threshold;

for i = 1:Ny
    for j = 1:Nx
        % 只在检测概率足够的区域计算GDOP
        if Pd_with_jam(i,j) >= Pd_threshold * 0.5
            x_t = x_grid(j);
            y_t = y_grid(i);
            
            % 构建几何矩阵H
            H = zeros(NR, 2);
            for r = 1:NR
                dx = x_t - radar_pos(r, 1);
                dy = y_t - radar_pos(r, 2);
                dist = sqrt(dx^2 + dy^2);
                if dist > 0.1  % 避免除零
                    H(r, 1) = dx / dist;
                    H(r, 2) = dy / dist;
                end
            end
            
            % GDOP = sqrt(trace((H'H)^-1))
            HtH = H' * H;
            if rcond(HtH) > 1e-10
                GDOP_grid(i,j) = sqrt(trace(inv(HtH)));
            else
                GDOP_grid(i,j) = 100;  % 病态，设大值
            end
        else
            GDOP_grid(i,j) = 100;
        end
    end
end

%% 7. 计算有效暴露区面积缩减率 eta_A
A_no_jam = sum(Pd_no_jam(:) >= Pd_threshold);
A_with_jam = sum(Pd_with_jam(:) >= Pd_threshold);

if A_no_jam > 0
    eta_A = (A_no_jam - A_with_jam) / A_no_jam;
else
    eta_A = 0;
end

%% 8. 记录日志
sim_log.radar_net.Pd_no_jam{sample_idx} = Pd_no_jam;
sim_log.radar_net.Pd_with_jam{sample_idx} = Pd_with_jam;
sim_log.radar_net.GDOP_grid{sample_idx} = GDOP_grid;
sim_log.radar_net.eta_A(sample_idx) = eta_A;

fprintf('    [Detection] 完成: eta_A = %.4f\n', eta_A);

end

%% ==================== Marcum Q函数 ====================
function Q = marcum_q(M, a, b)
% 一阶Marcum Q函数的近似
% Q_M(a, b) = 1 - P(M, (a^2+b^2)/2) * exp(-a*b) * I_0(a*b) (近似)
%
% 这里使用简化的近似公式

if a == 0
    Q = exp(-b^2/2);
    return;
end

if b == 0
    Q = 1;
    return;
end

% 使用Rice分布的累积分布函数
% 近似: Q ≈ 0.5 * erfc((b - a) / sqrt(2))  当a较大时
if a > 10
    Q = 0.5 * erfc((b - a) / sqrt(2));
else
    % 数值积分近似
    % 使用高斯-拉盖尔积分的简化版本
    n_terms = 50;
    Q = 0;
    for n = 0:n_terms
        term = ((a/b)^n) * besseli(n, a*b) * exp(-a*b);
        Q = Q + term;
    end
    Q = exp(-(a^2 + b^2)/2) * Q;
    Q = 1 - (1 - Q);  % 归一化
    Q = max(0, min(1, Q));
end

% 简化备用公式
if isnan(Q) || isinf(Q)
    snr_eff = a^2;
    Q = 1 - (1 - exp(-b^2/2)) * exp(-snr_eff/2);
    Q = max(0, min(1, Q));
end

end

