---
title: "FlexIDM 技术文档：基于李群/李代数的柔性多体系统 IDM 与 TIDM"
author: "项目代码整理版"
date: "2026-05-03"
geometry: margin=2.2cm
mainfont: "Noto Sans CJK SC"
CJKmainfont: "Noto Sans CJK SC"
fontsize: 11pt
---

# 项目定位

本项目面向柔性多体系统的运动学与动力学建模，核心对象是一类可用 Cosserat rod / 柔性管道描述的细长体。代码使用 `SE(3)` 李群描述截面位姿，使用 `se(3)` 李代数描述应变、速度和力旋量，并实现了两个核心算法：

- **IDM（Inverse Dynamics Model，逆动力学模型）**：在给定柔性广义坐标、速度、加速度及根部运动状态时，计算根部所需 wrench 和柔性模态广义力。
- **TIDM（Tangent Inverse Dynamics Model，切线逆动力学模型）**：对 IDM 残差进行一阶变分，得到用于隐式 Newmark-Newton 时间积分的解析切线矩阵/雅可比矩阵。

该代码已经从原始实验脚本整理为适合 GitHub 展示的库文件结构，包括 `src/` 核心函数、`config/` 参数构造器、`examples/` 示例、`tests/` 冒烟测试、`docs/` 文档和 CI 配置。

# 代码总体结构

整理后的目录结构如下：

```text
lie-flex-idm/
|-- src/
|   |-- liegroups/        # SO(3), SE(3), adjoint, hat/vee, quaternion 工具
|   |-- idm/              # 原递推 IDM 的 forward/backward sweep 组件
|   |-- models/           # Cosserat 梁/管道模型、IDM、TIDM、Newmark 积分
|   |-- spectral/         # Chebyshev/Legendre 配点与微分矩阵
|   |-- integration/      # 固定步长 ODE 工具
|   |-- rigid/            # 刚体动力学演示函数
|   |-- utils/            # 线性代数、水力摩擦等工具
|   `-- visualization/    # 中心线与姿态可视化
|-- config/               # 参数构造函数
|-- examples/             # 可复现实验脚本
|-- tests/                # MATLAB 冒烟测试
|-- docs/                 # 技术文档、API、架构说明
|-- assets/               # README 展示图/GIF
|-- data/reference/       # 小型参考数据
`-- legacy/               # 原始脚本，保留用于溯源
```

# 主要接口与数据流

## 主运行入口

推荐的项目使用方式如下：

```matlab
startup_flexid
[Const, Config] = beam_release_parameters('dt',0.005,'tFinal',10.0);
[Const, Kee, Dee] = compute_elastic_gains(Const, Config, 0);
[T,q,q_dot,q_dot_dot] = Time_integration_Newton_beam_released_spectral(Config.time, Const, Config);
```

其中：

- `startup_flexid`：将 `src/`、`config/`、`examples/` 加入 MATLAB 路径。
- `beam_release_parameters`：构造默认柔性管/梁模型参数。
- `compute_elastic_gains`：沿空间积分得到降阶刚度矩阵 `Kee` 和阻尼矩阵 `Dee`。
- `Time_integration_Newton_beam_released_spectral`：执行隐式 Newmark-Newton 时间积分。
- `IDM_ORIN_spectral`：每步计算名义逆动力学 generalized force。
- `TIDM_spectral`：每步计算切线逆动力学雅可比。

## 参数结构体

项目沿用了原代码的两个结构体：

| 结构体 | 作用 |
|---|---|
| `Const` | 物理参数、选择矩阵、惯性矩阵、当前广义状态、外载荷参数 |
| `Config` | 时间步长、空间网格、数值求解器选项、可视化/调试选项 |

典型字段包括：

| 字段 | 含义 |
|---|---|
| `Config.L` | 柔性体长度 |
| `Config.X` | ODE 空间积分网格 |
| `Config.V_a` | 六维应变中哪些分量参与降阶建模 |
| `Const.dim_base` | 柔性广义坐标维度，默认 15 |
| `Const.B` | 激活应变选择矩阵 |
| `Const.B_bar` | 约束/未激活应变选择矩阵 |
| `Const.M_cal` | 分布式 6x6 惯性矩阵 |
| `Const.Kee`, `Const.Dee` | 降阶刚度和阻尼矩阵 |
| `Const.q`, `Const.q_dot`, `Const.q_dot_dot` | 柔性广义坐标及其导数 |

# 李群/李代数建模约定

## 位姿与速度

柔性体截面位姿为

$$
g(X,t)=\begin{bmatrix}R(X,t)&r(X,t)\\0&1\end{bmatrix}\in SE(3),
$$

其中 `R` 为截面姿态，`r` 为中心线位置。代码中姿态主要通过四元数传播，避免直接对旋转矩阵积分造成正交性漂移。

速度采用 body twist：

$$
\eta(X,t)=\begin{bmatrix}\omega(X,t)\\v(X,t)\end{bmatrix}\in\mathbb{R}^6.
$$

wrench 采用如下顺序：

$$
F=\begin{bmatrix}\tau\\f\end{bmatrix},
$$

即前三维为力矩，后三维为力。

## 应变表示

柔性体的空间应变写为：

$$
\Xi(X,t)=\begin{bmatrix}\kappa(X,t)\\\gamma(X,t)\end{bmatrix},
$$

其中 `kappa` 是角应变/曲率，`gamma` 是平移应变。默认项目中激活前三个角应变分量，平移应变保持基准伸长状态。

降阶表示为：

$$
\Xi(X,t)=B\Phi(X,t)^Tq(t)+B_{\perp}\Xi_c+B\Xi_0.
$$

速度和加速度对应为：

$$
\dot{\Xi}(X,t)=B\Phi(X,t)^T\dot{q}(t), \qquad
\ddot{\Xi}(X,t)=B\Phi(X,t)^T\ddot{q}(t).
$$

该部分由 `Base_Phi.m` 构造。默认配置中三组角应变各使用 5 个基函数，因此 `Const.dim_base = 15`。

# 空间运动学递推

核心空间递推方程如下。

## 姿态积分

四元数沿空间坐标满足：

$$
Q'(X)=\frac{1}{2}\Omega(\Xi)Q.
$$

代码中对应函数为：

- `quaternion_dot2`
- `quaternion_to_matrice`
- `matrice_to_quaternion`

## 中心线积分

中心线位置满足：

$$
r'(X)=R(Q)\gamma(X),
$$

对应函数为 `r_dot`。

## twist 积分

body twist 的空间传播方程为：

$$
\eta'=-\operatorname{ad}_{\Xi}\eta+\dot{\Xi}.
$$

twist 加速度满足：

$$
\dot{\eta}'=-\operatorname{ad}_{\Xi}\dot{\eta}+\ddot{\Xi}-\operatorname{ad}_{\dot{\Xi}}\eta.
$$

这两个方程在 `IDM_ORIN_spectral.m` 和 `TIDM_spectral.m` 中通过谱配点积分求解。

# 谱配点空间积分

项目中的 `integral_spectral` 负责求解形如

$$
Y'(X)=A(X)Y(X)+b(X)
$$

的空间一阶线性系统。它使用 Chebyshev 或 Legendre 微分矩阵，将连续空间 ODE 转化为线性代数系统。当前谱版 IDM/TIDM 默认使用：

```matlab
[DX, X_grille] = cheb(N_noeuds-1, Config.L);
```

优点是：

1. 对光滑空间场具有高阶精度；
2. 同一积分器可复用到四元数、位置、速度、内力和广义力投影；
3. 便于和 TIDM 的变分方程共享离散结构。

# IDM 逆动力学算法

`IDM_ORIN_spectral` 的输入输出为：

```matlab
[F0, Q_a] = IDM_ORIN_spectral(q_0, r_0, eta_0, time, Const, Config)
```

其中：

- `q_0`：根部四元数；
- `r_0`：根部位置；
- `eta_0`：根部 body twist；
- `F0`：根部所需 wrench；
- `Q_a`：柔性模态广义力。

算法步骤为：

1. 在谱节点上计算 `Xi`、`Xi_dot`、`Xi_dot_dot`。
2. 沿空间正向积分 `QX`、`rX`、`eta_X`、`eta_dot_X`。
3. 调用 `Forces_exterieur` 计算每个节点处的分布式外载荷。
4. 从末端边界载荷开始反向积分内力 `Lambda_X`。
5. 将内力投影到模态空间，得到 `Q_a`。

内力递推方程可以写为：

$$
\Lambda' = \operatorname{ad}_{\Xi}^T\Lambda
+ M\dot{\eta} - \operatorname{ad}_{\eta}^TM\eta - \bar{F}.
$$

根部 wrench 为：

$$
F_0=-\Lambda(0).
$$

模态广义力为：

$$
Q_a=-\int_0^L \Phi(X,t)B^T\Lambda(X,t)\,dX.
$$

# TIDM 切线逆动力学算法

`TIDM_spectral` 的接口为：

```matlab
[F0, Q_a, J] = TIDM_spectral(qn_0,rn_0,q_0,r_0,eta_0,eta_dot_0,a,b,time,Const,Config)
```

其目标是计算隐式积分残差关于柔性广义坐标的雅可比矩阵。算法先执行名义 IDM 通道，然后对每个广义坐标方向构造扰动：

$$
\delta q=e_i.
$$

对应的应变扰动为：

$$
\delta\Xi=B\Phi^T\delta q.
$$

随后积分变分方程，依次得到：

- `Delta_psi_X`：截面位姿扰动；
- `Delta_eta_X`：twist 扰动；
- `Delta_eta_dot_X`：twist 加速度扰动；
- `Delta_Lambda_X`：内力扰动；
- `Delta_Qa`：广义力扰动。

每一列 `Delta_Qa` 被拼接为最终雅可比：

```matlab
Jee = [Jee, Delta_Qa];
J = Jee;
```

该解析切线模型相对于数值差分具有更好的结构一致性，也更适合用于隐式积分、模型预测控制或后续轨迹优化。

# 隐式 Newmark-Newton 时间积分

时间积分由 `Time_integration_Newton_beam_released_spectral` 实现。Newmark 参数为：

$$
\beta=\frac{1}{4},\qquad\gamma=\frac{1}{2}.
$$

预测步为：

$$
q_{n+1}^{(0)}=q_n+h\dot{q}_n+\left(\frac{1}{2}-\beta\right)h^2\ddot{q}_n,
$$

$$
\dot{q}_{n+1}^{(0)}=\dot{q}_n+(1-\gamma)h\ddot{q}_n.
$$

切线模型中的系数为：

$$
a=\frac{\gamma}{\beta h},\qquad b=\frac{1}{\beta h^2}.
$$

Newton 修正满足：

$$
\Delta q =(-J-aD-K)^{-1}r_q,
$$

并更新：

$$
q_{n+1}^{(k+1)}=q_{n+1}^{(k)}+\Delta q,
$$

$$
\dot{q}_{n+1}^{(k+1)}=\dot{q}_{n+1}^{(k)}+\frac{\gamma}{\beta h}\Delta q,
$$

$$
\ddot{q}_{n+1}^{(k+1)}=\ddot{q}_{n+1}^{(k)}+\frac{1}{\beta h^2}\Delta q.
$$

整理版代码加入了：

```matlab
Config.NewtonTol = 1e-6;
Config.MaxNewtonIterations = 50;
```

用于防止 Newton 迭代无上限运行。

# 外载荷与流固耦合项

`Forces_exterieur.m` 实现了分布式外载荷。当前保留的主要流体项为内部流速引起的惯性项。

分布式流体力近似为：

$$
f_{fluid}=-\rho_{fluid,L}\left(\dot{U}e_1+2\hat{\omega}_bUe_1+\hat{k}U^2e_1\right).
$$

分布式流体力矩近似为：

$$
\tau_{fluid}=-U\left(2J_f\dot{k}+J_f(\hat{\omega}_bk)+\hat{\omega}_bJ_fk+\hat{k}J_f\omega_b\right).
$$

最终 wrench 密度为：

$$
\bar{F}=\begin{bmatrix}\tau_{fluid}\\f_{fluid}+R^Tf_g\end{bmatrix}.
$$

默认情况下 `Const.Gamma_g = 0`，因此重力项被关闭，符合原始上传代码中的设置。

# 对原始代码的工程化修改

本次整理为了适合 GitHub 展示和求职项目包装，做了以下工程化改动：

1. **目录重组**：将脚本集合整理为 `src/`、`config/`、`examples/`、`tests/`、`docs/`。
2. **参数函数化**：将原脚本参数整理为 `beam_release_parameters.m`，避免运行时污染 workspace。
3. **路径管理**：新增 `startup_flexid.m`，统一管理 MATLAB path。
4. **移除硬编码路径**：原时间积分函数中存在 `D:/...` 写文件路径，整理版将其移出核心代码路径。
5. **Newton 安全机制**：新增 `Config.MaxNewtonIterations`，避免迭代不收敛时无限循环。
6. **冒烟测试**：新增李群工具与默认模型维度测试。
7. **展示文档**：新增 README、API Reference、Architecture、技术文档、License、Citation 和 GitHub Actions。

# 与机器人岗位的匹配点

该项目可在简历或面试中强调以下能力：

| 能力方向 | 项目证据 |
|---|---|
| 李群机器人建模 | SO(3)/SE(3) 指数映射、对数映射、adjoint、twist/wrench 变换 |
| 多体系统动力学 | IDM 前向/后向空间递推、内部 wrench 积分 |
| 柔性机器人/连续体机器人 | Cosserat rod 应变降阶建模与中心线重构 |
| 数值优化与线性化 | TIDM 解析切线模型和 Newton 迭代 |
| 物理仿真工程 | Newmark 隐式积分、谱配点、流固耦合外载荷 |
| 软件工程 | GitHub 库结构、文档、示例、测试、CI、参数封装 |

# 后续建议

为了进一步增强 GitHub 项目质量，建议继续补充：

1. TIDM 雅可比与有限差分雅可比的自动验证脚本；
2. 不同内部流速下的稳定性分析示例；
3. 多种载荷模型的配置化开关；
4. 面向连续体机器人或柔性机械臂的示例；
5. MATLAB class 封装，例如 `FlexibleCosseratRod`、`NewmarkTIDMIntegrator`；
6. 性能 profiling 与谱节点数收敛性分析。

# 结论

该项目的核心技术含量集中在李群/李代数建模、柔性体逆动力学、切线线性化和隐式数值积分。整理后的 GitHub 版本不仅可以复现实验仿真，还能够清晰展示机器人动力学、数值算法和工程化代码组织能力，适合作为机器人建模、动力学仿真、控制算法或软体/连续体机器人方向的求职作品集项目。

# 面向机器人动力学库的扩展用法

本节总结本次扩展后的推荐用法。扩展目标是把原始柔性系统研究代码进一步整理为一个可复用的机器人多体运动学/动力学库：底层保留 `SE(3)` / `se(3)` 李群工具和谱积分 IDM/TIDM 核心，上层提供配置化载荷、有限差分验证、连续体机器人示例和 MATLAB class 封装。这样其他刚柔耦合机器人、连续体机械臂、柔性连杆机器人也可以复用同一套坐标变换、递推动力学和切线线性化函数。

## 新增目录与文件

```text
src/
|-- robotics/             # 面向机器人用户的常用 SE(3)/se(3) 坐标变换包装函数
|-- api/                  # 简洁入口：flexid_idm, flexid_tidm, flexid_validate_tidm
|-- classes/              # FlexibleCosseratRod, NewmarkTIDMIntegrator
|-- validation/           # TIDM 解析雅可比 vs 有限差分雅可比验证
|-- loads/                # 配置化外载荷模型
config/
|-- load_model_presets.m  # vacuum/gravity/fluid/continuum_arm 等载荷预设
|-- continuum_arm_parameters.m
examples/
|-- validate_tidm_jacobian_demo.m
|-- run_continuum_arm_demo.m
tests/
|-- test_tidm_jacobian_fd.m
|-- test_robotics_wrappers.m
|-- test_load_model_presets.m
|-- test_class_api_smoke.m
```

## 推荐的三层 API

项目现在可以按三层方式使用。

第一层是底层函数，适合研究和调试：

```matlab
startup_flexid
[Const, Config] = beam_release_parameters('dt',0.01,'tFinal',0.1);
[Const, Kee, Dee] = compute_elastic_gains(Const, Config, 0);

[F0, Q_a] = IDM_ORIN_spectral(Const.q_0, Const.r_0, Const.eta_0, 0, Const, Config);
Beta = 1/4; Gamma = 1/2;
a = Gamma/(Beta*Config.dt);
b = 1/(Beta*Config.dt^2);
[F0, Q_a, J] = TIDM_spectral(Const.q_0, Const.r_0, Const.q_0, Const.r_0, ...
    Const.eta_0, Const.eta_dot_0, a, b, Config.dt, Const, Config);
```

第二层是函数式机器人 API，适合其他项目直接调用：

```matlab
startup_flexid
[Const, Config] = continuum_arm_parameters('length',0.6,'gravity',9.81);
[F0, Q_a] = flexid_idm(Const, Config, 'time', 0.0);
result = flexid_validate_tidm(Const, Config, 'epsilon',1e-6,'tolerance',1e-2);
```

第三层是 MATLAB class API，适合封装到机器人仿真、控制或优化工程中：

```matlab
startup_flexid
rod = FlexibleCosseratRod.continuumArm('length',0.6,'tipForce',[0;0;0;0;0;-0.5]);
rod = rod.withLoadPreset('continuum_arm');

[F0, Q_a] = rod.inverseDynamics(0.0);

integrator = NewmarkTIDMIntegrator(rod);
[a,b] = integrator.tangentCoefficients();
[~,~,J] = rod.tangentInverseDynamics(a,b,rod.Config.dt);
```

三层 API 调用的是同一套底层算法，因此结果可互相验证。推荐在论文/算法开发阶段用底层函数，在机器人软件工程阶段用 class API。

# TIDM 雅可比与有限差分自动验证

## 背景

`TIDM_spectral` 返回的 `J` 是隐式 Newmark-Newton 迭代中的解析切线矩阵。它不是简单的 `partial Q_a / partial q`，而是包含 Newmark 约束下速度和加速度随新一步坐标变化的切线关系：

$$
\delta \dot q = a\,\delta q, \qquad
\delta \ddot q = b\,\delta q,
$$

其中

$$
a=\frac{\Gamma}{\Beta h}, \qquad b=\frac{1}{\Beta h^2}.
$$

因此有限差分验证时不能只扰动 `Const.q`，还必须同步扰动：

```matlab
Const_plus.q         = Const.q         + eps*e_i;
Const_plus.q_dot     = Const.q_dot     + a*eps*e_i;
Const_plus.q_dot_dot = Const.q_dot_dot + b*eps*e_i;
```

新增函数 `finite_difference_tidm_jacobian` 和 `validate_tidm_jacobian_fd` 正是按照这个规则构造有限差分参考矩阵。

## 自动验证脚本

运行：

```matlab
startup_flexid
run examples/validate_tidm_jacobian_demo.m
```

或者直接调用：

```matlab
[Const, Config] = beam_release_parameters('dt',0.01,'tFinal',0.02,'UFluid',2.0);
Config.LoadModels = load_model_presets('fluid_transport');
[Const, Kee, Dee] = compute_elastic_gains(Const, Config, 0);

Beta = 1/4; Gamma = 1/2;
a = Gamma/(Beta*Config.dt);
b = 1/(Beta*Config.dt^2);

result = validate_tidm_jacobian_fd(Const.q_0, Const.r_0, Const.q_0, Const.r_0, ...
    Const.eta_0, Const.eta_dot_0, a, b, Config.dt, Const, Config, ...
    'epsilon', 1e-6, 'tolerance', 1e-2, 'verbose', true);
```

`result` 的主要字段包括：

| 字段 | 含义 |
|---|---|
| `result.passed` | 是否低于给定相对误差阈值 |
| `result.J_tidm` | TIDM 解析雅可比 |
| `result.J_fd` | 有限差分雅可比 |
| `result.abs_error_fro` | Frobenius 绝对误差 |
| `result.rel_error_fro` | Frobenius 相对误差 |
| `result.max_abs_error` | 元素级最大绝对误差 |

轻量测试默认不会运行完整有限差分验证，因为它需要多次调用谱积分 IDM。若要在本地或 CI 中启用：

```matlab
setenv('RUN_EXPENSIVE_TESTS','1')
run_all_tests
```

## 工程意义

这个验证脚本可以作为修改以下模块后的回归测试：

- `TIDM_spectral.m` 中的变分方程；
- `Forces_exterieur.m` 与 `evaluate_external_loads.m` 中的外载荷模型；
- `Base_Phi.m` 中的应变基函数；
- `integral_spectral.m` / `cheb.m` 中的空间离散方式；
- Newmark 参数 `Beta`、`Gamma` 或时间步长 `dt`。

对机器人岗位展示而言，这体现了对解析雅可比、数值线性化和隐式积分稳定性的工程验证能力。

# 多种载荷模型的配置化开关

原始代码中外载荷直接写在 `Forces_exterieur.m` 内。现在该函数保留原接口，但内部委托给：

```matlab
evaluate_external_loads(X,q,r,eta,Const,Config,eta_dot,Xi,Xi_dot,time)
```

载荷由 `Config.LoadModels` 控制。推荐使用预设：

```matlab
Config.LoadModels = load_model_presets('vacuum');          % 无外载荷
Config.LoadModels = load_model_presets('gravity_only');    % 仅重力
Config.LoadModels = load_model_presets('fluid_transport'); % 原柔性管道流体输运载荷
Config.LoadModels = load_model_presets('fluid_pressure');  % 流体输运 + 压力梯度
Config.LoadModels = load_model_presets('continuum_arm');   % 连续体机械臂：重力 + 末端载荷，无内部流体
```

底层结构体可进一步覆盖：

```matlab
loads = load_model_presets('continuum_arm');
loads.linearDrag.enabled = true;
loads.linearDrag.coefficient = [0.01;0.01;0.01;0.05;0.05;0.05];
loads.quadraticDrag.enabled = true;
loads.quadraticDrag.coefficient = 0.02*ones(6,1);
Config.LoadModels = loads;
```

当前支持的载荷族如下：

| 载荷族 | 字段 | 说明 |
|---|---|---|
| 重力 | `loads.gravity.enabled` | 将世界坐标重力转换到材料坐标系 |
| 内部流体 | `loads.internalFluid.enabled` | 柔性管道内部流动产生的惯性/输运项 |
| 压力梯度 | `loads.internalFluid.pressureGradient` | Darcy 摩擦和压力项 |
| 完整附加质量 | `loads.internalFluid.fullBodyAddedMass` | 可选的 `v_dot + omega x v` 平动附加质量项 |
| 末端载荷 | `loads.endpointForce.enabled` | 将 `Const.F1` 映射为末端边界 wrench |
| 线性阻尼 | `loads.linearDrag.enabled` | 分布式 `-diag(c) eta` |
| 二次阻尼 | `loads.quadraticDrag.enabled` | 分布式 `-diag(c)|eta|eta` |
| 自定义载荷 | `loads.custom.enabled` | 用户函数句柄返回任意分布式 wrench |

自定义载荷函数签名为：

```matlab
[wrench, wrenchPrime] = my_load(X,q,r,eta,Const,Config,eta_dot,Xi,Xi_dot,time)
```

其中 `wrench` 采用 `[moment; force]` 顺序，且位于材料/body 坐标系。

# 连续体机器人与柔性机械臂示例

新增参数构造器：

```matlab
[Const, Config] = continuum_arm_parameters('length',0.6, ...
    'gravity',9.81, ...
    'tipForce',[0;0;0;0;0;-0.5], ...
    'initialBendAmplitude',0.06);
```

该构造器复用 Cosserat rod 降阶模型，但关闭内部流体项，启用重力和末端 wrench，更接近连续体机械臂/柔性连杆的应用场景。

运行示例：

```matlab
startup_flexid
run examples/run_continuum_arm_demo.m
```

示例会执行：

1. 构造连续体机械臂参数；
2. 调用 `FlexibleCosseratRod.inverseDynamics` 计算根部 wrench 和广义力；
3. 调用 `TIDM_spectral` 计算切线雅可比；
4. 使用 `Forward_eta` 重构中心线并绘制三维形状。

这种示例更适合 GitHub 求职展示，因为它把项目从单一柔性管道 benchmark 扩展为通用的柔性机器人动力学框架。

# MATLAB class 封装

## `FlexibleCosseratRod`

该类位于：

```text
src/classes/FlexibleCosseratRod.m
```

典型用法：

```matlab
rod = FlexibleCosseratRod.fromBeamRelease('dt',0.01,'tFinal',0.2);
rod = rod.withLoadPreset('fluid_transport');
[F0, Q_a] = rod.inverseDynamics(0.0);
```

连续体机械臂用法：

```matlab
rod = FlexibleCosseratRod.continuumArm('length',0.6,'tipForce',[0;0;0;0;0;-0.5]);
rod = rod.setState(rod.Const.q, zeros(rod.Const.dim_base,1), zeros(rod.Const.dim_base,1));
[X, state] = rod.reconstructShape(0.0);
```

主要方法：

| 方法 | 作用 |
|---|---|
| `fromBeamRelease` | 构造原始柔性管道 benchmark |
| `continuumArm` | 构造连续体机器人/柔性机械臂模型 |
| `setState` | 设置 `q/q_dot/q_dot_dot` |
| `setBaseState` | 设置根部四元数、位置、twist |
| `setLoadModels` / `withLoadPreset` | 设置外载荷模型 |
| `inverseDynamics` | 调用 `IDM_ORIN_spectral` |
| `tangentInverseDynamics` | 调用 `TIDM_spectral` |
| `validateTangentJacobian` | 调用有限差分验证脚本 |
| `reconstructShape` | 调用 `Forward_eta` 重构中心线 |
| `simulate` | 调用 Newmark-Newton 时间积分 |

## `NewmarkTIDMIntegrator`

该类位于：

```text
src/classes/NewmarkTIDMIntegrator.m
```

典型用法：

```matlab
rod = FlexibleCosseratRod.fromBeamRelease('dt',0.01,'tFinal',0.1);
integrator = NewmarkTIDMIntegrator(rod, 'Tolerance',1e-6, 'MaxNewtonIterations',30);
[a,b] = integrator.tangentCoefficients();
result = integrator.simulate();
```

主要方法：

| 方法 | 作用 |
|---|---|
| `tangentCoefficients` | 返回 Newmark/TIDM 中的 `a,b` |
| `updateKinematics` | 根据 `q_{n+1}` 更新 `q_dot/q_dot_dot` |
| `simulate` | 执行完整时间积分 |
| `validateTangentJacobian` | 对当前模型执行 TIDM 有限差分验证 |

# 常用坐标变换与李群李代数函数整理

为了让其他多体机器人也能复用本项目，新增 `src/robotics` 包装了一组命名更直观的函数。这些函数内部调用原始 `src/liegroups` 实现，保持数学约定一致。

## SO(3) 基础

| 函数 | 说明 |
|---|---|
| `flexid_hat3(w)` | 三维向量到反对称矩阵，满足 `hat(w)*v = cross(w,v)` |
| `flexid_vee3(S)` | `hat3` 的逆映射 |
| `Exp_SO3_(theta)` | 原始 SO(3) 指数映射 |
| `Log_SO3_(R)` | 原始 SO(3) 对数映射 |
| `flexid_quat_to_rot(q)` | scalar-first 四元数 `[q0 q1 q2 q3]` 到旋转矩阵 |
| `flexid_rot_to_quat(R)` | 旋转矩阵到 scalar-first 四元数 |

示例：

```matlab
w = [0.1; -0.2; 0.05];
R = Exp_SO3_(w);
w_back = Log_SO3_(R);
```

## SE(3) 与 twist

| 函数 | 说明 |
|---|---|
| `flexid_hat6(xi)` | 6D twist/strain `[omega; v]` 到 `se(3)` 矩阵 |
| `flexid_vee6(Xi_hat)` | `hat6` 的逆映射 |
| `flexid_expSE3(xi)` | `se(3)` 指数映射到 4x4 齐次变换 |
| `flexid_logSE3(g)` | `SE(3)` 对数映射到 6D 向量 |
| `flexid_make_transform(R,r)` | 由 `R,r` 构造齐次矩阵 |
| `flexid_split_transform(g)` | 从齐次矩阵拆出 `R,r` |
| `flexid_adjointSE3(g)` | 计算 `SE(3)` adjoint 矩阵 |
| `flexid_ad(xi)` | 计算 `se(3)` 小 adjoint 矩阵 |

示例：

```matlab
xi = [0.1; -0.2; 0.05; 0.3; 0.1; -0.4];
g = flexid_expSE3(xi);
xi_back = flexid_logSE3(g);
Ad = flexid_adjointSE3(g);
ad_xi = flexid_ad(xi);
```

## 坐标和物理量约定

整个库采用以下约定：

| 物理量 | 顺序/坐标系 |
|---|---|
| twist / strain | `[angular; linear] = [omega; v]` 或 `[kappa; gamma]` |
| wrench | `[moment; force] = [tau; f]` |
| 四元数 | scalar-first `[q0;q1;q2;q3]` |
| 默认速度 | body/material frame 表示 |
| `SE(3)` 位姿 | `g = [R r; 0 1]` |

如果接入其他机器人库，例如 Robotics System Toolbox、Pinocchio、Drake 或自研刚体动力学代码，最需要注意的是 wrench/twist 顺序是否一致。有些库采用 `[linear; angular]` 或 `[force; moment]`，接入时需要显式置换。

# 将本项目作为通用机器人动力学库使用

推荐扩展新机器人模型时遵循以下流程：

1. **定义构型变量**：确定广义坐标 `q` 如何映射到 Cosserat 应变或多体关节空间。
2. **定义位姿递推**：如果是连续体/柔性体，复用 `Forward_eta`、`IDM_ORIN_spectral`；如果是离散多体机器人，可复用 `src/liegroups` 和 `src/robotics` 的 SE(3) 工具构建每段变换。
3. **定义惯性与弹性**：填充 `Const.M_cal`、`Const.Kee`、`Const.Dee` 或自定义对应函数。
4. **定义载荷模型**：通过 `Config.LoadModels` 选择或组合重力、端点载荷、阻尼、流体、自定义接触/环境 wrench。
5. **计算逆动力学**：调用 `flexid_idm` 或 `rod.inverseDynamics`。
6. **计算线性化**：调用 `flexid_tidm`、`rod.tangentInverseDynamics` 或有限差分验证工具。
7. **用于控制/优化**：将 `Q_a` 和 `J` 接入 Newton 求解、MPC、轨迹优化或参数辨识。

一个最小通用模板为：

```matlab
startup_flexid
[Const, Config] = continuum_arm_parameters('length',0.5);
Config.LoadModels = load_model_presets('continuum_arm');

rod = FlexibleCosseratRod(Const, Config);
rod = rod.setState(q, q_dot, q_dot_dot);
[F0, Qa] = rod.inverseDynamics(t);

integrator = NewmarkTIDMIntegrator(rod);
[a,b] = integrator.tangentCoefficients(dt);
[~,~,J] = rod.tangentInverseDynamics(a,b,t);
```

这样包装后，项目不再只是某个柔性管道实验脚本，而是一个包含李群运动学、逆动力学、切线线性化、可配置载荷和时间积分的机器人动力学工具库。
