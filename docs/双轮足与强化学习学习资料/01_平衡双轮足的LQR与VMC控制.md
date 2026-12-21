# 从平衡双轮足到人形强化学习（一）：串联腿的 LQR、VMC 与执行控制

[系列目录](README.md) · 第一篇／共两篇 · [下一篇：伯克利人形强化学习](02_从LQR到伯克利人形强化学习.md)

本文按 DM 工程的正常平衡控制结构，说明机构几何、状态估计、LQR／PID、VMC 与电机执行之间的关系。控制周期标称为 1 ms，在线计算使用实际采样间隔。初始化、自起立和失能模式不在本文范围内。

## 1. 控制架构与符号

![串联腿底盘的反馈与执行控制架构](图片/流程图/01_双轮足控制闭环.svg)

底盘使用四个关节电机和两个轮毂电机。每侧腿以两个主动关节角描述，虚拟腿由长度与摆角描述。各控制量定义如下。

| 符号 | 含义 | 单位 |
|---|---|---|
| φ₁、φ₄ | 两个主动关节在机构坐标中的角度 | rad |
| φ₀ | 虚拟腿在机构平面内的角度 | rad |
| L₀ | 虚拟腿长 | m |
| θ | 由机构腿角与机体 pitch 合成的平衡反馈角 | rad |
| φ | 机体 pitch | rad |
| x、v | 沿行进方向的位置与速度 | m、m/s |
| T | 轮毂控制力矩 | N·m |
| Tp | 虚拟腿的等效摆动力矩 | N·m |
| F | 沿虚拟腿方向的支撑力 | N |
| T₁、T₄ | 两主动关节在机构坐标中的力矩 | N·m |

六状态向量和设计输入为：

$$
X=[\theta,\dot\theta,x,\dot x,\phi,\dot\phi]^T,
\qquad u=[T,T_p]^T.
$$

L₀ 用于调度增益 K(L₀)，不列入上述六状态。F 由腿长控制、重力前馈和横滚补偿叠加得到，不属于六状态 LQR 的设计输入。

## 2. 串联腿的机构几何

本例采用串联腿，两个主动轴间距 l₅=0。保留五连杆形式的机构坐标表达，便于计算虚拟腿长、腿角与力映射。

![机构坐标及连杆定义](图片/2.Publish_InvertedPendulum_VMC.jpg)

机构图的 x 轴向右、y 轴向下。杆长取：

$$
l_1=l_4=0.1785\ \mathrm m,\qquad
l_2=l_3=0.2125\ \mathrm m,\qquad l_5=0.
$$

取主动轴 A 为坐标原点、E 为 (l₅,0)，主动杆末端 B、D 的坐标为：

$$
B=\begin{bmatrix}l_1\cos\phi_1\\l_1\sin\phi_1\end{bmatrix},\qquad
D=\begin{bmatrix}l_5+l_4\cos\phi_4\\l_4\sin\phi_4\end{bmatrix}.
$$

末端 C 同时满足两段连杆的约束：

$$
C=B+l_2[\cos\phi_2,\sin\phi_2]^T
 =D+l_3[\cos\phi_3,\sin\phi_3]^T.
$$

记 Δx=xD−xB、Δy=yD−yB，定义：

$$
A_0=2l_2\Delta x,\quad B_0=2l_2\Delta y,\quad
C_0=l_2^2+\Delta x^2+\Delta y^2-l_3^2.
$$

定义几何判别式 Dg=A₀²+B₀²−C₀²。选择图示装配分支后：

$$
\phi_2=2\operatorname{atan2}\left(B_0+\sqrt{A_0^2+B_0^2-C_0^2},A_0+C_0\right).
$$

由 C 的坐标得到：

$$
\phi_3=\operatorname{atan2}(y_C-y_D,x_C-x_D),
$$

$$
L_0=\sqrt{(x_C-l_5/2)^2+y_C^2},\qquad
\phi_0=\operatorname{atan2}(y_C,x_C-l_5/2).
$$

正常工作域要求 Dg≥0、L₀>0，且力映射分母 sin(φ₃−φ₂) 远离零。半角式的 atan2 两个参数不得同时为零；该参数化退化时应改用闭环几何约束求解。角度按连续装配分支展开。闭链约束奇异与任务雅可比降秩均应排除在正常工作域之外。

## 3. 反馈状态与参考轨迹

### 3.1 角度与速度估计

DM 工程对左右两侧使用相同的反馈角定义：

$$
\phi=\mathrm{pitch},\qquad
\theta=\operatorname{wrap}\left(\phi_0-\phi-\frac{\pi}{2}\right).
$$

wrap 表示工程中的角度区间处理。局部差分与线性化选取不跨越角度分支边界的连续区间。模型与增益必须采用相同的反馈角定义。若作可逆局部坐标变换 δX′=SδX，则 A′=SAS⁻¹、B′=SB、K′=KS⁻¹，参考零点也须同步变换。

φ̇ 由 IMU pitch 角速度提供；θ̇ 由反馈角差分并滤波获得。轮运动信息与机体运动加速度进入卡尔曼滤波器，输出前向速度估计 v。

### 3.2 位置与参考位置同时积分

正常控制下，DM 工程对实际位置和参考位置分别积分：

$$
x_{k+1}=x_k+v_k\Delta t_k,\qquad
x^d_{k+1}=x^d_k+v^d_k\Delta t_k.
$$

位置和速度误差为：

$$
e_x=x-x^d,\qquad e_v=v-v^d.
$$

因此恒速命令对应移动的位置参考；停车时 vd=0，参考位置保持，形成位置保持目标。

## 4. 从动力学到离散 LQR

### 4.1 固定腿长的平衡模型

在固定 L₀、轮地纯滚动和直立平衡点附近建模。令广义坐标 ξ=[θ,x,φ]ᵀ，动力学写成：

$$
\mathcal M(\xi;L_0)\ddot\xi+
\mathcal C(\xi,\dot\xi;L_0)\dot\xi+
\mathcal g(\xi;L_0)=\mathcal B(\xi;L_0)u.
$$

其中质量矩阵来自各刚体平动、转动动能，重力项来自势能，输入矩阵由 T、Tp 的作用方向确定。采用拉格朗日法时：

$$
\frac{d}{dt}\frac{\partial\mathcal L}{\partial\dot\xi}
-\frac{\partial\mathcal L}{\partial\xi}=\mathcal B u,
\qquad\mathcal L=\mathcal T-\mathcal U.
$$

由此整理成 Ẋ=f(X,u;L₀)，在平衡点求雅可比：

$$
\delta\dot X=A(L_0)\delta X+B(L_0)\delta u,
\quad A=\left.\frac{\partial f}{\partial X}\right|_*,\quad
B=\left.\frac{\partial f}{\partial u}\right|_*.
$$

这是局部模型。固定腿长模型不包含快速伸缩腿引入的全部动力学耦合。

### 4.2 代价函数与数字控制

连续代价取：

$$
J=\int_0^\infty(\delta X^TQ\delta X+\delta u^TR\delta u)\,dt,
\qquad Q\succeq0,\ R\succ0.
$$

状态误差定义为 δX=X−X*，输入偏差为 δu=u−u*。Q 惩罚状态偏差，R 惩罚控制投入。各分量单位不同，比较权重大小必须结合状态和输入的尺度；对 Q、R 同乘一个正数不改变最优增益。力矩平方是控制投入指标，不等于机械能；机械功率为力矩与角速度的乘积。

将模型和代价按零阶保持离散化，得到 Ad、Bd、Qd、Rd 和交叉项 Nd。离散 Riccati 方程为：

$$
P=A_d^TPA_d+Q_d-
(A_d^TPB_d+N_d)(R_d+B_d^TPB_d)^{-1}(B_d^TPA_d+N_d^T).
$$

对应增益为：

$$
K_d=(R_d+B_d^TPB_d)^{-1}(B_d^TPA_d+N_d^T),\qquad
\delta u_k=-K_d\delta X_k.
$$

离散每步代价为 δXᵀQdδX+2δXᵀNdδu+δuᵀRdδu。Nd 表示离散化引入的状态—输入交叉项，即使连续代价未设交叉项，离散 Nd 也不必为零。

当 Rd 正定、代价块矩阵半正定、系统可稳定，且消去交叉项后的系统与状态权重满足可检测条件时，可获得唯一的半正定稳定化 Riccati 解。`lqrd` 用于将连续模型及代价转换为数字控制增益。固定工作点的离散闭环要求 Ad−BdKd 的所有特征值位于单位圆内。

以上推导针对平衡点调节。跟踪非静止轨迹时，参考应满足系统动力学，并配置对应前馈输入；单纯将任意 Xd 代入 −K(X−Xd) 不构成一般轨迹跟踪解。DM 的位置参考通过积分构造，并由后述组合控制器跟踪。

### 4.3 变腿长增益调度

在腿长网格上离线求解 Kd，再对每个增益元素做三次拟合：

$$
K_{ij}(L_0)=a_{ij,3}L_0^3+a_{ij,2}L_0^2+a_{ij,1}L_0+a_{ij,0}.
$$

控制周期内用实测 L₀ 求 K。拟合使用范围应限制在已设计的腿长区间；采样点之间也要检查增益误差和闭环极点。固定参数模型的稳定性分析与变参数闭环分析是两个层次。

## 5. DM 正常控制：姿态反馈与位移串级控制

六状态 LQR 提供平衡控制的设计基线。DM 的组合控制结构将位置、速度调节交给串级 PID，将姿态反馈保留在 LQR 支路中。

取左右腿平均位置和速度为 x̄、v̄，参考位置为 x̄d。轮端与腿端各设置一组位置／速度控制器：

$$
v_w^*=C_{x,w}(\bar x^d-\bar x),\qquad
T_x=C_{v,w}(v_w^*-\bar v),
$$

$$
v_j^*=C_{x,j}(\bar x^d-\bar x),\qquad
T_{p,x}=C_{v,j}(v_j^*-\bar v).
$$

C 表示相应 PID 算子，内部包含积分状态、实际采样间隔、积分限幅和输出限幅。其误差约定为“目标−反馈”。两组控制器允许对轮端与腿端的位移响应分别整定。

姿态反馈取相应 LQR 增益行作用于 θ、θ̇、φ、φ̇；位置与速度不再重复加入这一姿态支路。组合关系为：

$$
T=T_{\mathrm{att}}+T_x,\qquad
T_p=T_{p,\mathrm{att}}-T_{p,x}+T_{p,\mathrm{coord}}.
$$

令 eθ=θ−θoffset、eφ=φ−φoffset。两行 LQR 姿态反馈分别写为：

$$
T_{\mathrm{att}}=-K_{11}e_\theta-K_{12}\dot\theta
-0.8(K_{15}e_\phi+K_{16}\dot\phi),
$$

$$
T_{p,\mathrm{att}}=-K_{21}e_\theta-K_{22}\dot\theta
-K_{25}e_\phi-K_{26}\dot\phi.
$$

每侧使用本侧腿长计算 K。左右腿协调项由腿角差及其导数形成 PD，按左右相反符号加入 Tp；航向控制通过左右轮差动力矩实现。图中 T、Tp 表示各支路叠加后的结果。

这套结构是 LQR 姿态反馈与 PID 调节的组合控制器。其完整闭环性能应按组合结构评价，不能直接套用未经拆分的六状态 LQR 最优性结论。

## 6. 支撑力：腿长串级 PID、重力与 Roll 补偿

正常腿长目标取 Ld=0.20 m。每侧先用位置环产生腿长速度目标，再由速度环产生调节力：

$$
\dot L_i^*=C_{L,i}(L_d-L_i),\qquad
F_{L,i}=C_{\dot L,i}(\dot L_i^*-\dot L_i),\quad i\in\{L,R\}.
$$

重力前馈与 Roll 调节组合为：

$$
F_L=F_{L,L}+\frac{Mg}{2}\cos\theta_L+F_{\mathrm{roll}},
$$

$$
F_R=F_{L,R}+\frac{Mg}{2}\cos\theta_R-F_{\mathrm{roll}}.
$$

横滚补偿采用机体横滚角及其角速度的 PD 反馈。$F_{\mathrm{roll}}$ 在支撑力支路中按力相加，单位为 N；对应 PD 增益的单位分别为 N/rad 和 N·s/rad。这里 M 是配置中的机体质量，重力前馈是每腿分担载荷的控制近似，不是完整逆动力学补偿。

## 7. VMC：从虚拟广义力到主动关节力矩

定义：

$$
q_a=[\phi_1,\phi_4]^T,\quad y=[\phi_0,L_0]^T,\quad
w=[T_p,F]^T,\qquad\dot y=J_v(q_a)\dot q_a.
$$

虚功与功率一致性给出：

$$
\tau_a^T\dot q_a=w^T\dot y,
\qquad\boxed{\tau_a=J_v^Tw}.
$$

其元素可直接由第 2 节的几何约束微分求得。例如第一主动关节对应：

$$
\frac{\partial\phi_0}{\partial\phi_1}
=\frac{l_1\cos(\phi_0-\phi_3)\sin(\phi_1-\phi_2)}{L_0\sin(\phi_3-\phi_2)},
$$

$$
\frac{\partial L_0}{\partial\phi_1}
=\frac{l_1\sin(\phi_0-\phi_3)\sin(\phi_1-\phi_2)}{\sin(\phi_3-\phi_2)}.
$$

第二主动关节对应：

$$
\frac{\partial\phi_0}{\partial\phi_4}
=\frac{l_4\cos(\phi_0-\phi_2)\sin(\phi_3-\phi_4)}{L_0\sin(\phi_3-\phi_2)},
$$

$$
\frac{\partial L_0}{\partial\phi_4}
=\frac{l_4\sin(\phi_0-\phi_2)\sin(\phi_3-\phi_4)}{\sin(\phi_3-\phi_2)}.
$$

因而 T₁=(∂φ₀/∂φ₁)Tp+(∂L₀/∂φ₁)F，T₄=(∂φ₀/∂φ₄)Tp+(∂L₀/∂φ₄)F。第一类导数无量纲，第二类导数单位为 m，输出均为 N·m。虚拟广义力与坐标正方向必须功率共轭。

VMC 完成力映射，不求解完整的惯性、重力与接触动力学；它与关节位置 PD 是不同算子。

## 8. 执行接口：关节 MIT 与轮毂电流控制

DM 使用两条不同的执行通道：

| 通道 | 控制量与接口 |
|---|---|
| 关节电机 | VMC 力矩经过方向变换、限幅，经 MIT 模式发送 |
| 轮毂电机 | T 经方向变换、限幅，换算为 DJI 电流指令 |

正常关节力矩控制令 MIT 的 Kp=Kd=0，力矩目标通过前馈字段发送。关节命令不叠加位置／速度 PD 项；上位控制器根据状态反馈计算力矩，驱动器通过内部电流闭环执行。

轮端电流换算为：

$$
I_w^*=T_w/K_t,\qquad d_w=k_I I_w^*.
$$

$K_t$ 为工程标定的轮端有效力矩常数，$k_I$ 为电流到协议数据的换算系数。两者必须与传动减速比的计入方式一致。

正常下发前，左轮取方向反号；右腿两个关节取方向反号；左腿两个关节保留机构输出方向。机构坐标、编码器坐标和电机坐标通过这些显式变换连接。

## 9. 验证与衔接

配套脚本 `examples/check_wheel_leg_vmc.py` 用数值差分核对几何雅可比与 VMC 力映射。闭环验证还需检查固定腿长下的离散极点、增益调度与 PID 支路叠加后的稳定性，以及整机跟踪、饱和和抗扰响应。几何检验通过不代表整机稳定。

下一篇转向伯克利人形：由神经网络生成关节位置目标，通过 PD 执行，并用 PPO 优化策略参数。

[继续阅读第二篇：以伯克利人形为例](02_从LQR到伯克利人形强化学习.md) · [返回目录](README.md)
