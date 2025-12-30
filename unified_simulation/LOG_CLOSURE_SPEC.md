# 统一日志闭包规范 (Log Closure Specification)

## 概述

本规范定义了第五章统一仿真的日志数据结构，确保**一次仿真运行**能够产出第三章和第四章全部指标计算所需的完整数据。

---

## 设计原则

| 原则 | 说明 |
|------|------|
| **统一时间轴** | 所有数据按相同时间步 `t ∈ [1, T]` 记录 |
| **统一对象定义** | 雷达、无人机的状态变量命名、单位、取值范围一致 |
| **完整闭包** | 覆盖第三章+第四章全部指标的输入需求 |
| **双尺度兼容** | 同时支持宏观（km级）和微观（m级）仿真 |

---

## 日志结构总览

```
log
├── radar(NR)           % 雷达态势日志
├── uav_jam(NU)         % 无人机干扰行为日志
├── uav_kin(NU)         % 无人机运动学日志
├── uav_belief(NU)      % 无人机信念日志
├── radar_net           % 雷达网宏观效能日志
├── coverage            % 覆盖指标日志
├── swarm               % 集群性能日志
├── entropy             % 熵指标日志
├── sector              % 有效干扰扇区日志
├── detections          % 雷达点迹日志
└── meta                % 元数据
```

---

## 1. 雷达态势日志 `log.radar(r)`

**支撑指标**：第四章环境熵 $H_{env}$，第三章干扰效能计算

| 字段 | 类型 | 维度 | 单位 | 说明 |
|------|------|------|------|------|
| `freq(t)` | double | [1×T] | GHz | 工作频率时序 |
| `power(t)` | double | [1×T] | dBm | 发射功率时序 |
| `angle(t)` | double | [1×T] | ° | 波束指向时序 |
| `mode(t)` | int | [1×T] | - | 工作模式编码 |
| `change_flag(t,:)` | bool | [T×3] | - | 参数变化标志 [freq, power, angle] |

**与原始仿真对应关系**：
- `environment_entropy.m` 中的 `radar_f`, `radar_p`, `radar_theta`

---

## 2. 无人机干扰行为日志 `log.uav_jam(i)`

**支撑指标**：
- 第四章：行为熵 $H_{beh}$、传递熵 $TE$
- 第三章：覆盖系数 $C_\phi$, $C_\theta$, $C_f$

| 字段 | 类型 | 维度 | 单位 | 说明 |
|------|------|------|------|------|
| `target_radar` | int | scalar | - | 目标雷达编号 |
| `freq(t)` | double | [1×T] | GHz | 干扰频率时序 |
| `power(t)` | double | [1×T] | dBm | 干扰功率时序 |
| `az(t)` | double | [1×T] | ° | 方位指向时序 |
| `el(t)` | double | [1×T] | ° | 俯仰指向时序 |
| `bw_az(t)` | double | [1×T] | ° | 方位波束宽度 |
| `bw_el(t)` | double | [1×T] | ° | 俯仰波束宽度 |
| `bw_freq(t)` | double | [1×T] | GHz | 频率带宽 |
| `state_code(t)` | int | [1×T] | - | 离散状态编码（用于行为熵） |

**与原始仿真对应关系**：
- `UAV_jam0520.m` 中的 `Aj_freq`, `Aj_power`, `Aj_angle`
- `untitled3.m` 中的 `phi_j`, `psi_az`, `psi_el`, `B_j`

---

## 3. 无人机运动学日志 `log.uav_kin(i)`

**支撑指标**：第三章集群性能指标 $S_{conn}$, $\rho_{out}$, $\rho_{eff}$, $f_{col}$

| 字段 | 类型 | 维度 | 单位 | 说明 |
|------|------|------|------|------|
| `pos(t,:)` | double | [T×3] | m | 微观位置 [x, y, z] |
| `vel(t,:)` | double | [T×3] | m/s | 速度向量 |
| `speed(t)` | double | [1×T] | m/s | 速度模长 |
| `pos_macro(t,:)` | double | [T×2] | km | 宏观位置 [x, y] |
| `altitude(t)` | double | [1×T] | km | 飞行高度 |

**与原始仿真对应关系**：
- `multi_scenario_comparison_3d.m` 中的无人机位置数据
- `collision_frequency_sim.m` 中的轨迹数据

---

## 4. 无人机信念日志 `log.uav_belief(i)`

**支撑指标**：第四章协作熵减增益 $G_{coll}$

| 字段 | 类型 | 维度 | 说明 |
|------|------|------|------|
| `b_freq{t}` | cell | {1×T} | 频率信念分布 |
| `b_power{t}` | cell | {1×T} | 功率信念分布 |
| `b_angle{t}` | cell | {1×T} | 角度信念分布 |

**与原始仿真对应关系**：
- `environment_entropy.m` 中的 `belief_freq`, `belief_power`, `belief_theta`

---

## 5. 雷达网宏观效能日志 `log.radar_net`

**支撑指标**：第三章检测概率 $P_d$、GDOP、有效暴露区 $\eta_A$

| 字段 | 类型 | 维度 | 单位 | 说明 |
|------|------|------|------|------|
| `x_grid` | double | [1×Nx] | km | X轴网格 |
| `y_grid` | double | [1×Ny] | km | Y轴网格 |
| `Nx`, `Ny` | int | scalar | - | 网格尺寸 |
| `sample_times` | int | [1×n] | - | 采样时刻 |
| `Pd_no_jam{k}` | cell | [Ny×Nx] | - | 无干扰检测概率 |
| `Pd_with_jam{k}` | cell | [Ny×Nx] | - | 有干扰检测概率 |
| `GDOP_grid{k}` | cell | [Ny×Nx] | - | GDOP分布 |
| `eta_A(k)` | double | [1×n] | - | 面积缩减率 |

**与原始仿真对应关系**：
- `detection_probability_simulation_mainlobe_scan.m` 中的检测概率网格
- `detection_area_reduction_analysis.m` 中的面积计算

---

## 6. 覆盖指标日志 `log.coverage`

**支撑指标**：第三章覆盖系数

| 字段 | 类型 | 维度 | 说明 |
|------|------|------|------|
| `C_phi(t)` | double | [1×T] | 方位覆盖系数 |
| `C_theta(t)` | double | [1×T] | 俯仰覆盖系数 |
| `C_f(t)` | double | [1×T] | 频率覆盖系数 |
| `Delta_phi(t)` | double | [1×T] | 方位覆盖范围 ° |
| `Delta_theta(t)` | double | [1×T] | 俯仰覆盖范围 ° |
| `Delta_f(t)` | double | [1×T] | 频率覆盖范围 GHz |
| `merged_az{t}` | cell | - | 合并后的方位区间 |
| `merged_el{t}` | cell | - | 合并后的俯仰区间 |
| `merged_f{t}` | cell | - | 合并后的频率区间 |

**与原始仿真对应关系**：
- `untitled3.m` 中的覆盖计算逻辑

---

## 7. 集群性能日志 `log.swarm`

**支撑指标**：第三章集群性能指标

| 字段 | 类型 | 维度 | 说明 |
|------|------|------|------|
| `S_conn(t)` | double | [1×T] | 综合连通性 |
| `S_gcc(t)` | double | [1×T] | 全局连通性 |
| `S_dens(t)` | double | [1×T] | 局部连通密度 |
| `rho_out(t)` | double | [1×T] | 离群比例 |
| `rho_eff(t)` | double | [1×T] | 有效机动比例 |
| `f_col(t)` | double | [1×T] | 碰撞频率 |
| `outlier_mask(:,t)` | bool | [NU×T] | 离群标记 |
| `maneuver_scores(:,t)` | double | [NU×T] | 机动得分 |
| `neighbor_counts(:,t)` | int | [NU×T] | 邻居数 |
| `distances_to_center(:,t)` | double | [NU×T] | 到中心距离 |

**与原始仿真对应关系**：
- `multi_scenario_comparison_3d.m` → $S_{conn}$, $S_{gcc}$
- `outlier_ratio_simulation.m` → $\rho_{out}$
- `maneuver_ratio_simulation.m` → $\rho_{eff}$
- `collision_frequency_sim.m` → $f_{col}$

---

## 8. 熵指标日志 `log.entropy`

**支撑指标**：第四章群智涌现指标

| 字段 | 类型 | 维度 | 说明 |
|------|------|------|------|
| `H_env_f(r,t)` | double | [NR×T] | 频率维度环境熵 |
| `H_env_p(r,t)` | double | [NR×T] | 功率维度环境熵 |
| `H_env_th(r,t)` | double | [NR×T] | 角度维度环境熵 |
| `H_env_total(r,t)` | double | [NR×T] | 总环境熵 |
| `G_coll_f(r,t)` | double | [NR×T] | 频率协作增益 |
| `G_coll_p(r,t)` | double | [NR×T] | 功率协作增益 |
| `G_coll_th(r,t)` | double | [NR×T] | 角度协作增益 |
| `G_coll_total(r,t)` | double | [NR×T] | 总协作增益 |
| `H_beh(t)` | double | [1×T] | 群体行为熵 |
| `H_beh_local(i,t)` | double | [NU×T] | 局部行为熵 |
| `TE_E2B(t)` | double | [1×T] | 环境→行为传递熵 |
| `MrSE(k)` | double | [1×n] | 多关系结构熵 |
| `MrSE_times` | int | [1×n] | MrSE采样时刻 |

**与原始仿真对应关系**：
- `environment_entropy.m` → $H_{env}$, $G_{coll}$
- `UAV_jam0520.m` → $H_{beh}$
- `TE_main.m` → $TE_{E \to B}$
- `main_experiment.m` + `calculate_mrse.m` → $MrSE$

---

## 9. 有效干扰扇区日志 `log.sector`

**支撑指标**：第三章有效干扰扇区 $\Omega_{wc}$

| 字段 | 类型 | 维度 | 说明 |
|------|------|------|------|
| `Omega_wc{r,t}` | cell | [NR×T] | 各雷达的有效干扰扇区 |
| `total_sector_angle(r,t)` | double | [NR×T] | 总干扰扇区角度 |

---

## 10. 雷达点迹日志 `log.detections`

**支撑指标**：第四章结构熵 $MrSE$

| 字段 | 类型 | 维度 | 说明 |
|------|------|------|------|
| `sample_times` | int | [1×n] | 采样时刻 |
| `point_clouds{r,k}` | cell | [NR×n] | 点迹集合 |
| `track_tables{r,k}` | cell | [NR×n] | 航迹表 |

**与原始仿真对应关系**：
- `generate_radar_graph_paired.m` 中的点迹生成逻辑

---

## 11. 元数据 `log.meta`

| 字段 | 类型 | 说明 |
|------|------|------|
| `created_time` | string | 日志创建时间 |
| `config` | struct | 完整配置备份 |
| `version` | string | 日志版本号 |
| `description` | string | 日志描述 |

---

## 指标-日志映射表

### 第三章指标

| 指标 | 公式 | 所需日志字段 |
|------|------|-------------|
| $C_\phi^{cl}$ | $\Delta\phi / 360$ | `uav_jam.az`, `uav_jam.bw_az` |
| $C_\theta^{cl}$ | $\Delta\theta / 30$ | `uav_jam.el`, `uav_jam.bw_el` |
| $C_f^{cl}$ | $\Delta f / 4$ | `uav_jam.freq`, `uav_jam.bw_freq` |
| $P_d$ | Marcum Q函数 | `radar`, `uav_jam`, `uav_kin.pos_macro` |
| $\sigma_r$, $\sigma_\phi$, $\sigma_\theta$ | CRLB | `radar`, `uav_jam` |
| $\eta_A$ | $(A_0 - A_j)/A_0$ | `radar_net.Pd_*` |
| $\Omega_{wc}$ | 扇区求交 | `sector.Omega_wc` |
| $S_{conn}$ | $S_{dens} \times S_{gcc}$ | `uav_kin.pos` |
| $\rho_{out}$ | 离群计数/N | `swarm.outlier_mask` |
| $\rho_{eff}$ | 有效机动计数/N | `swarm.maneuver_scores` |
| $f_{col}$ | 碰撞计数/总对数 | `uav_kin.pos` |

### 第四章指标

| 指标 | 公式 | 所需日志字段 |
|------|------|-------------|
| $H_{env}^{(d)}$ | $-\sum p \log p$ | `radar`, `uav_belief` |
| $G_{coll}$ | $H_{ind} - H_{coop}$ | `uav_belief` |
| $H_{beh}$ | $-\sum p(s) \log p(s)$ | `uav_jam.state_code` |
| $TE_{E \to B}$ | 信息论公式 | `radar`, `uav_jam` |
| $MrSE$ | 结构熵公式 | `detections.point_clouds` |

---

## 使用示例

```matlab
% 加载配置
cfg = config_unified();

% 初始化日志闭包
log = init_log_closure(cfg);

% 仿真循环
for t = 1:cfg.basic.T
    % ... 更新状态 ...
    
    % 记录日志
    log.radar(r).freq(t) = radar_state(r).freq;
    log.uav_jam(i).freq(t) = uav_state(i).freq;
    log.uav_kin(i).pos(t, :) = uav_state(i).pos;
    % ... 
end

% 保存日志
save('simulation_log.mat', 'log', 'cfg');
```

---

## 版本历史

| 版本 | 日期 | 说明 |
|------|------|------|
| 1.0 | 2024-12 | 初始版本，完整覆盖第三章+第四章指标 |

