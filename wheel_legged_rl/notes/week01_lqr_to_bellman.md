# 第 1 周：从 LQR 到 Bellman 方程

> 双轮足 RL 自学 · 第 1 周讲义 · 练习代码：[../code/week01_lqr_bellman.py](../code/week01_lqr_bellman.py)

**一句话结论：你早就会解 Bellman 方程了。** Riccati 方程，就是 Bellman 方程在"线性模型 + 二次代价"这个特例下的解析解。强化学习做的是同一件事，只不过模型未知、系统非线性、还有接触，只能靠采样加神经网络去近似。

$$
\underbrace{x^\top P x}_{\text{价值}} = \min_u\Big[\underbrace{x^\top Q x + u^\top R u}_{\text{这一步的代价}} + \underbrace{(Ax+Bu)^\top P (Ax+Bu)}_{\text{剩下的价值}}\Big]
\quad\Longleftrightarrow\quad
V^*(s) = \max_a\Big[r(s,a) + \gamma\,\mathbb{E}\big[V^*(s')\big]\Big]
$$

---

## 先看对照表

| LQR / 控制 | RL | 大白话 |
|---|---|---|
| 状态 $x$ | 状态 $s$（state） | 机器人此刻的样子 |
| 控制量 $u$ | 动作 $a$（action） | 这一步要输出什么 |
| $x' = Ax + Bu$ | 转移 $P(s'\mid s,a)$ | 做完动作后会变成什么样；RL 不需要知道公式 |
| 代价 $x^\top Qx + u^\top Ru$ | 奖励 $r(s,a)$ 的负数 | 这一步好不好 |
| 反馈律 $u = -Kx$ | 策略 $\pi(a\mid s)$ | 看到状态后怎么出动作 |
| cost-to-go $x^\top Px$ | 价值函数 $V(s)$ | 从这里出发，往后总共值多少 |
| Riccati 方程 | Bellman 最优方程 | 价值函数满足的自洽关系 |
| Riccati 往回递推 | 值迭代（value iteration） | 反复套 Bellman 方程直到收敛 |
| Q 矩阵、R 矩阵的选择 | reward 设计 | 告诉系统你在乎什么 |
| （通常没有） | 折扣因子 $\gamma$ | 往前看多远 |

注意符号方向：控制习惯**最小化代价**，RL 习惯**最大化奖励**。两边差一个负号：$r = -(x^\top Qx + u^\top Ru)$，对应 $V_{\text{RL}}(x) = -x^\top Px$。

## 第一步：LQR 本来就是动态规划

离散 LQR：系统 $x_{k+1} = Ax_k + Bu_k$，找一串控制使总代价最小：

$$J = \sum_{k=0}^{\infty}\big(x_k^\top Q x_k + u_k^\top R u_k\big)$$

动态规划的思路是**别一次性优化整条轨迹，只想一步**。定义 $V(x)$ 为"从 $x$ 出发、以后一直最优控制，总共还要付多少代价"（cost-to-go）。那么：

$$V(x) = \min_u\big[x^\top Qx + u^\top Ru + V(Ax+Bu)\big]$$

这就是 Bellman 方程。LQR 的特殊之处在于 $V$ 恰好是二次型 $V(x) = x^\top Px$。代进去，对 $u$ 求导令其为零：

$$u^* = -\underbrace{(R + B^\top PB)^{-1}B^\top PA}_{K}\,x$$

再代回，得到离散代数 Riccati 方程（DARE）：

$$P = Q + A^\top PA - A^\top PB\,(R + B^\top PB)^{-1}B^\top PA$$

> **关键认识**：用 `scipy.linalg.solve_discrete_are` 或 MATLAB `dlqr` 求 K，本质上就是在解 Bellman 方程。只是因为 $V$ 是二次型，无穷维的函数方程压缩成了关于矩阵 $P$ 的代数方程。

**值迭代 = Riccati 迭代**：从 $P_0 = 0$ 开始，反复把当前 $V$ 代进 Bellman 方程右边算出新的 $V$，这在 RL 里叫 value iteration，在控制里就是 Riccati 差分方程往回递推，会收敛到同一个 $P$。

## 第二步：换成 RL 的语言

MDP（Markov Decision Process）包括五样东西：

- **状态 $s$**：对应 $x$。双轮足里是机身姿态、角速度、关节角、轮速等。
- **动作 $a$**：对应 $u$。legged_gym 里通常是关节目标位置。
- **转移 $P(s'\mid s,a)$**：对应 $Ax + Bu$，可以随机，而且 RL 算法不需要知道它的公式，只要能采样。
- **奖励 $r(s,a)$**：对应 $-(x^\top Qx + u^\top Ru)$，但可以是任意形状。
- **折扣因子 $\gamma \in [0,1)$**。

**策略 $\pi(a\mid s)$** 对应 $u = -Kx$，区别是 RL 的策略一般是神经网络，训练时是随机的（输出高斯分布再采样），这样才能探索。

**回报（return）**：

$$G_t = \sum_{k=0}^{\infty}\gamma^k r_{t+k}$$

**两个价值函数**：

- $V^\pi(s) = \mathbb{E}_\pi[G_t \mid s_t = s]$：从 $s$ 出发、一直按 $\pi$ 走，平均能拿多少。对应 $-x^\top Px$。
- $Q^\pi(s,a) = \mathbb{E}_\pi[G_t \mid s_t = s, a_t = a]$：先做动作 $a$，之后再按 $\pi$ 走。

**两种 Bellman 方程**：

- 期望方程（评价给定策略，对应"已知 K 求 P"的离散 Lyapunov 方程）：
  $$V^\pi(s) = \mathbb{E}_{a\sim\pi}\Big[r(s,a) + \gamma\,\mathbb{E}_{s'}\big[V^\pi(s')\big]\Big]$$
- 最优方程（找最好的策略，对应 DARE）：
  $$V^*(s) = \max_a\Big[r(s,a) + \gamma\,\mathbb{E}_{s'}\big[V^*(s')\big]\Big]$$

> PPO 用的是**期望方程**：Critic 只学当前策略的 $V^\pi$，策略改进交给 Actor。

## 第三步：LQR 也有 Q 函数，这是通往 model-free 的桥

（注意命名冲突：$Q(x,u)$ 是 Q 函数，$Q$ 矩阵是状态权重。）

$$Q(x,u) = x^\top Qx + u^\top Ru + (Ax+Bu)^\top P(Ax+Bu) = \begin{bmatrix}x\\u\end{bmatrix}^{\top}\underbrace{\begin{bmatrix}Q + A^\top PA & A^\top PB\\ B^\top PA & R + B^\top PB\end{bmatrix}}_{H}\begin{bmatrix}x\\u\end{bmatrix}$$

对 $u$ 求最小：$u^* = -H_{uu}^{-1}H_{ux}\,x$，和前面的 $K$ 完全一样。**妙处在于：只要知道 $H$ 就能算出 $K$，不需要 $A$ 和 $B$。** 而 $H$ 可以从采集的 $(x, u, \text{代价}, x')$ 数据里用最小二乘拟合出来（Bradtke 等人 1994 年的 LQR Q-learning）。深度 RL 把这个思路推广：$V$ 或 $Q$ 用神经网络表示，转移从仿真里采样。

## 折扣因子 γ：决定策略"往前看多远"

有效时间范围约 $1/(1-\gamma)$ 步。legged_gym 默认 $\gamma = 0.99$，策略频率 50 Hz（每步 0.02 s），即往前看约 100 步 ≈ **2 秒**。

**一个漂亮的等价关系**：带折扣的 LQR 代价 $\sum_k\gamma^k(x_k^\top Qx_k + u_k^\top Ru_k)$，令 $\tilde x_k = \gamma^{k/2}x_k$、$\tilde u_k = \gamma^{k/2}u_k$，就变回无折扣形式，动力学变成

$$\tilde x_{k+1} = \sqrt\gamma A\,\tilde x_k + \sqrt\gamma B\,\tilde u_k$$

也就是说，**折扣等于让控制器以为系统"更稳定一点"**。练习脚本对双积分器（dt = 0.02 s，Q = diag(10, 1)，R = 0.1）的结果：

| γ | 位置增益 K₁ | 闭环极点模 |
|---|---|---|
| 1.0 | 9.47 | 0.9467 |
| 0.99 | 8.25 | 0.9514 |
| 0.9 | 2.19 | 0.9808 |

γ 越小，控制器越"懒"，不愿意现在花控制量去换远期收益，增益变小，闭环变慢。

**放到 TWIP 上检验**：TWIP 的不稳定极点 $p \approx 15.2$ rad/s，50 Hz 下离散特征值 $e^{15.2\times0.02} \approx 1.355$。乘上 $\sqrt{0.99} \approx 0.995$ 后约 1.348，**仍大于 1**，所以折扣后的问题依然"看得见"这个不稳定性，最优策略一定会镇定它。反过来，若 $\gamma = 0.5$，$\sqrt{0.5}\times1.355 \approx 0.96 < 1$，"放任它倒下"的折扣代价是有限的，最优策略可能根本不去镇定。这就是平衡类任务的 γ 不能太小的原因。

> 实际的 legged_gym 里，摔倒还会触发 episode 终止（termination），从而拿不到之后的奖励，这是另一层"逼它别倒"的机制。

## 既然 Riccati 这么好用，RL 为什么不直接解它？

LQR 的前提在双轮足上全都不成立：

1. **模型未知或不准**：摩擦、deadzone、电流环偏置很难写成准确的 A、B。
2. **非线性**：腿的运动学、姿态大角度变化。
3. **接触和混合动力学**：打滑、腾空、落地。
4. **约束**：力矩饱和、关节限位。

| 控制里的做法 | RL 里的对应 | 在 legged_gym 里是什么 |
|---|---|---|
| $V(x) = x^\top Px$ 二次型 | 用神经网络表示 $V(s)$ | PPO 的 Critic |
| $u = -Kx$ 线性反馈 | 用神经网络表示 $\pi(a\mid s)$ | PPO 的 Actor（一个 MLP） |
| 用 A、B 算期望 | 从仿真里采样估计期望 | 几千个并行环境一起采样 |
| 值迭代 / Riccati 递推 | 策略评估 + 策略改进交替进行 | PPO 每轮：采样 → 更新 Critic → 更新 Actor |
| Hewer / Kleinman 算法（策略迭代） | 策略迭代的近似版本 | PPO 本质上是一种近似策略迭代 |

## 写 reward，就是在选 Q 和 R

和 Bryson's rule 选 Q/R 是同一件事，只是自由度更大：

- **跟踪项**（如跟踪速度指令）：对应 $x^\top Qx$。legged_gym 常用 $\exp(-\text{误差}^2/\sigma)$，有界，不会因一次大误差让奖励爆掉。
- **正则项**（力矩、动作变化率、关节加速度）：对应 $u^\top Ru$，防止抖动、费电、伤电机。
- **惩罚项**（摔倒、碰撞、关节超限）：约束的软化版本。

> 读代码时留意：legged_gym 会把每个 reward 的 scale 再乘上 dt；配置里的 `only_positive_rewards` 会把每步总奖励截断在 0 以上。调 reward 最重要的是**各项之间的相对大小**。

## 练习：亲手验证"值迭代 = Riccati"

代码见 [../code/week01_lqr_bellman.py](../code/week01_lqr_bellman.py)，只需要 numpy 和 scipy。预期输出：

```text
值迭代 255 次收敛, 与 DARE 一致: True
K = [[9.467 5.377]]
gamma=1.0   K=[[9.47 5.38]]  闭环极点模=[0.9467 0.9467]
gamma=0.99  K=[[8.25 4.9 ]]  闭环极点模=[0.9514 0.9514]
gamma=0.9   K=[[2.19 1.94]]  闭环极点模=[0.9808 0.9808]
```

**进阶小作业（可选）**

1. **换成 TWIP**：把 A、B 换成 TWIP 线性化模型离散化后的矩阵，看 γ 从 0.99 降到 0.5 时闭环极点模什么时候超过 1。
2. **model-free 版本**：不用 A、B，随机给一些 u、仿真出 (x, u, 代价, x′) 数据，用最小二乘拟合 H，再用 $K = H_{uu}^{-1}H_{ux}$ 算增益，和 DARE 比较。

## 自测

<details><summary>为什么说 Riccati 方程是 Bellman 方程的特例？</summary>

线性动力学加二次代价下，价值函数恰好是二次型 V(x)=xᵀPx。代进 Bellman 方程、对 u 求最小，函数方程就压缩成了关于 P 的代数方程，也就是 DARE。
</details>

<details><summary>Bellman 期望方程和最优方程的区别？PPO 的 Critic 学的是哪个？</summary>

期望方程评价给定策略（对应已知 K 求 P 的 Lyapunov 方程）；最优方程直接找最优策略（对应 DARE）。PPO 的 Critic 学当前策略的 V^π，用的是期望方程。
</details>

<details><summary>γ = 0.99、策略频率 50 Hz 时，策略大概往前看多久？</summary>

约 1/(1−γ) = 100 步，每步 0.02 s，大约 2 秒。
</details>

<details><summary>为什么 γ 太小时，平衡类任务可能学不会？</summary>

带折扣的问题等价于把 A 乘以 √γ。若 √γ 乘以不稳定特征值小于 1，放任系统发散的折扣代价是有限的，最优策略可能不去镇定它。
</details>

<details><summary>LQR 的 Q 函数为什么是通往 model-free 的桥？</summary>

Q(x,u) 是 [x;u] 的二次型 H，最优增益只依赖 H（K = H_uu⁻¹H_ux），不依赖 A、B。H 可以从数据里最小二乘拟合，所以不知道模型也能求出最优控制。
</details>

---

**下周**：[策略梯度与 Actor-Critic](week02_policy_gradient_actor_critic.md)。
