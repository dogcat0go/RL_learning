# 第 2 周：策略梯度与 Actor-Critic

> 双轮足 RL 自学 · 第 2 周讲义 · 练习代码：[../code/week02_pg_lqr.py](../code/week02_pg_lqr.py)

**一句话结论：策略梯度的思路很简单，难点全在"噪声太大"。** 上周是先学价值、再从价值推出策略；这周直接对策略参数求梯度，让好动作的概率变大。从 REINFORCE 到 baseline 再到 Actor-Critic 加 GAE，每一步改进做的都是同一件事：**在不改变梯度期望的前提下，把估计的噪声压下去。**

同一个双积分器、同一个增益 K = [3, 2]，每批 64 个环境，重复估计 100 次梯度（练习脚本实际运行结果）：

| 估计方法 | 与真实梯度方向的平均余弦相似度 | 方向大致正确的比例 |
|---|---|---|
| REINFORCE | 0.29 | 71% |
| 加 baseline | 0.57 | 86% |
| **Actor-Critic（GAE）** | **0.97** | **100%** |

纯 REINFORCE 有将近三成的时候会把参数往**错误**方向推；Actor-Critic 加 GAE 100 次全部方向正确。PPO 用的就是后者。

---

## 第一步：策略为什么要是随机的

LQR 策略是确定的：$u = -Kx$。RL 训练时用的是**随机**策略，最常见的是高斯策略：

$$a = \mu_\theta(s) + \sigma\,\varepsilon,\qquad \varepsilon \sim \mathcal N(0,1)$$

$\mu_\theta(s)$ 是网络输出的均值动作，$\sigma$ 是探索噪声。在 rsl_rl 里，Actor 只输出均值，$\sigma$ 是单独的可学习参数，初值由 `init_noise_std` 决定。

为什么要加噪声？这就是**持续激励（persistent excitation）**：只有动作有变化，才知道"换一个动作，结果会变好还是变坏"。

> 部署到实机时用确定性的均值动作 $\mu_\theta(s)$，不加噪声。

## 第二步：策略梯度定理，让好动作的概率变大

目标 $J(\theta) = \mathbb E_{\pi_\theta}[G]$。难点：回报依赖环境动力学，没法直接对 $\theta$ 求导。关键技巧是 $\nabla p = p\,\nabla\log p$（log-derivative trick），把梯度从环境挪到策略上：

$$\nabla_\theta J = \mathbb E\Big[\sum_t \nabla_\theta\log\pi_\theta(a_t\mid s_t)\cdot G_t\Big]$$

只有 $\log\pi_\theta$ 需要求导，而策略是我们自己写的网络；环境只负责给出 $G_t$。这正是它 model-free 的原因。

**大白话：噪声方向 × 回报。** 对高斯策略，$\nabla_\mu\log\pi = (a-\mu)/\sigma^2 = \varepsilon/\sigma$，所以

$$\Delta\mu \propto \varepsilon\cdot G$$

这次随机往某个方向偏了一点，结果好就多往这个方向偏，结果差就往反方向调。思路和**极值搜索控制（extremum seeking）**几乎一样。对线性策略 $u = -Kx + \sigma\varepsilon$，有 $\nabla_K\log\pi = -\varepsilon\,x^\top/\sigma$，练习里就用这个式子直接从采样学 K。

**只看"之后"的回报（reward-to-go）**：时刻 $t$ 的动作不影响之前的奖励，所以 $G_t$ 只累加从 $t$ 往后的奖励。只做到这一步的算法叫 **REINFORCE**。

## 第三步：减掉一个 baseline，变成 advantage

REINFORCE 噪声大的直观原因：LQR 里每步奖励都是负的，$G_t$ 总是负的，于是不管动作好坏，所有动作的概率都被"往下压"，有用的信息淹没在一个很大的公共偏移量里。

减掉一个只和状态有关的基准 $b(s)$：

$$\nabla_\theta J = \mathbb E\Big[\nabla_\theta\log\pi_\theta(a_t\mid s_t)\cdot\big(G_t - b(s_t)\big)\Big]$$

**不改变期望**，因为 $\mathbb E_{a\sim\pi}[\nabla\log\pi(a\mid s)] = \nabla\sum_a\pi(a\mid s) = \nabla 1 = 0$。练习里只用"同一时刻所有环境的平均回报"当 baseline，相似度就从 0.29 升到 0.57。

最好的 baseline 是 $V^\pi(s)$，减掉它就得到 **advantage**：

$$A^\pi(s,a) = Q^\pi(s,a) - V^\pi(s)$$

> **大白话**：advantage 回答"这个动作比平均水平好多少"。它剔除了状态本身好不好，只留下动作选得好不好。

## 第四步：Actor-Critic，用一个网络来学 baseline

- **Actor**：策略网络 $\pi_\theta$，出动作，用策略梯度更新。
- **Critic**：价值网络 $V_\phi(s)$，估计当前策略下状态值多少，用来算 advantage。它学的是 Bellman **期望**方程（上周的 Lyapunov 方程那一侧）。

**TD 误差：一步就能估出 advantage**

$$\delta_t = r_t + \gamma V_\phi(s_{t+1}) - V_\phi(s_t)$$

意思是"实际拿到的减去原本预期的"。Critic 准确时，$\delta_t$ 的期望恰好是 advantage。好处是噪声小，代价是依赖 Critic、有偏差。

## 第五步：GAE，在偏差和噪声之间调一个旋钮

$$\hat A_t^{\text{GAE}} = \sum_{l=0}^{\infty}(\gamma\lambda)^l\,\delta_{t+l}$$

| λ 取值 | 等价于 | 偏差 | 噪声 |
|---|---|---|---|
| λ = 0 | 一步 TD 误差 δ | 大（全靠 Critic） | 小 |
| **λ = 0.95** | **legged_gym 默认值** | 小 | 中等 |
| λ = 1 | 完整回报减 V，即 G − V | 无 | 大 |

**两个"往前看多远"，别搞混**（legged_gym 默认 γ = 0.99，λ = 0.95，50 Hz）：

| | 含义 | 步数 | 时间 |
|---|---|---|---|
| γ | 优化目标关心多远的未来 | 约 100 步 | ≈ 2 秒 |
| γλ ≈ 0.94 | 算 advantage 时用多少步真实奖励，之后交给 Critic | 约 17 步 | ≈ 0.34 秒 |

## 这些东西在 rsl_rl 代码里的位置

不同版本文件结构略有不同，找不到时直接搜关键词：

| 概念 | 搜这个关键词 | 看什么 |
|---|---|---|
| Actor 网络和探索噪声 σ | `ActorCritic`、`init_noise_std` | Actor 输出均值动作，σ 是单独的可学习参数 |
| Critic 网络 | `ActorCritic` 里的 critic、`evaluate` | 输入可以和 Actor 不同（特权信息，阶段 D 会讲） |
| GAE | `compute_returns`、`lam` | 从最后一步往前递推 δ 和 advantage，和练习里的 `gae()` 一样 |
| advantage 归一化 | `advantages`、`mean`、`std` | 每批 advantage 减均值、除标准差 |
| 超时 bootstrap | `time_outs` | 时间截断的那一步，用 Critic 估值补回未来价值 |
| γ 和 λ 的配置 | `gamma`、`lam` | 默认 0.99 和 0.95 |

> **超时（time-out）的处理**：因为时间到而结束，和因为摔倒而结束，是两回事。摔倒后确实没有未来奖励；时间到只是训练上的截断，机器人本来还能继续拿奖励。rsl_rl 会在超时那一步用 Critic 估值把"本来还能拿到的价值"补回去。练习实验 2 里学到的 K 和 Riccati 答案有一点差距，原因之一就是简化版没做这个处理。

## 练习：亲眼看噪声是怎么被压下去的

代码见 [../code/week02_pg_lqr.py](../code/week02_pg_lqr.py)，只需要 numpy 和 scipy，几秒钟跑完。还是上周的双积分器（dt = 0.02 s），但**不用 A、B 去算**，只通过采样学增益 K。256 个"并行环境"就是 legged_gym 几千个并行环境的缩小版。

- **实验 1**：固定 K = [3, 2]，用三种方法各估计 100 次梯度，比较方向和真实梯度有多接近。
- **实验 2**：从 K = [1, 1] 开始，用 Actor-Critic 加 GAE 训练 1000 轮，看 K 能否接近 Riccati 最优答案。

预期输出（随机种子固定，可复现）：

```text
实验 1: 在 K0 = [3, 2] 处, 每批 64 个环境, 重复 100 次
  REINFORCE            与真实梯度方向的平均余弦相似度 = 0.29   方向对(>0)的比例 = 71%
  加 baseline           与真实梯度方向的平均余弦相似度 = 0.57   方向对(>0)的比例 = 86%
  Actor-Critic (GAE)   与真实梯度方向的平均余弦相似度 = 0.97   方向对(>0)的比例 = 100%

实验 2: 从 K = [1, 1] 开始训练, 每轮 256 个并行环境
  第   1 轮  K = [[1.1 1.1]]
  第 100 轮  K = [[4.93 3.67]]
  第 300 轮  K = [[7.02 4.86]]
  第 600 轮  K = [[7.91 5.5 ]]
  第 1000 轮  K = [[8.11 5.51]]
  Riccati (γ=0.99) 给出的最优 K = [[8.25 4.9 ]]
```

**怎么读这个结果**

- **实验 1**：三种方法估计的是同一个梯度，期望一样，区别只在噪声。
- **实验 2**：只靠采样，K 从 [1, 1] 学到 [8.11, 5.51]，位置增益很接近 Riccati 的 8.25。速度增益偏大，主要因为回合只有 3 秒（150 步）、Critic 也没考虑时间，学到的是"3 秒有限时域"下的最优。
- 它花了 **1000 轮**才收敛，而上周值迭代 255 次就收敛了。model-free 的代价是样本效率低，这也是 legged_gym 要用几千个环境并行采样的原因。

**动手改一改（每次只改一处，先写预测）**

1. **改 λ**：`lam` 设成 0、0.5、0.95、1.0，看实验 1 里 GAE 那一行怎么变。λ = 1 时会接近哪一行？
2. **改探索噪声**：`sigma` 从 2.0 改成 0.5 和 5.0，看实验 2 的收敛速度和最终 K。
3. **去掉 Critic**：实验 2 里把 `"Actor-Critic (GAE)"` 换成 `"加 baseline"`，比较最终 K 离最优有多远。
4. **进阶：把步长调大**：学习率 0.1 改成 0.5 甚至更大，观察 K 会不会突然跳到很差的值甚至发散。这正是下周 PPO 要解决的问题。

## 自测

<details><summary>策略梯度定理里，为什么不需要知道环境的动力学？</summary>

log-derivative trick 把梯度挪到了 log π 上，只有策略需要求导，而策略是我们自己写的网络。环境只负责提供采样得到的回报 G。
</details>

<details><summary>减掉 baseline 为什么不改变梯度的期望？</summary>

任意状态下 E[∇log π(a|s)] = ∇Σπ(a|s) = ∇1 = 0。baseline 只和状态有关，乘上期望为零的量，整体期望还是零。它只改变方差。
</details>

<details><summary>advantage 的大白话含义？为什么比直接用回报好？</summary>

advantage = Q − V，即这个动作比当前策略的平均水平好多少。它剔除了状态本身好坏的影响，只保留动作选择的信息，所以噪声小得多。
</details>

<details><summary>TD 误差 δ 和 G − V 各有什么优缺点？λ 怎么取舍？</summary>

δ 只用一步真实奖励，噪声小但依赖 Critic、有偏差；G − V 用完整真实回报，无偏但噪声大。λ = 0 就是 δ，λ = 1 就是 G − V，中间按 (γλ)^l 混合，legged_gym 默认 0.95。
</details>

<details><summary>按 legged_gym 默认参数，γ 和 γλ 分别对应往前看多远？</summary>

γ = 0.99 对应约 100 步、2 秒，决定优化目标关心多远的未来；γλ ≈ 0.94 对应约 17 步、0.34 秒，决定算 advantage 时用多少步真实奖励。
</details>

---

**上周**：[从 LQR 到 Bellman 方程](week01_lqr_to_bellman.md)　**下周**：PPO，给每一步的更新加一个"安全带"——对照 rsl_rl 的 `ppo.py`，拆开 clip、KL 自适应学习率、多轮 mini-batch 更新。
