# 双轮足 RL 学习指南

> 目标：从 RL 理论出发，在 mjlab 上用 Upkie 轮足做迭代实验，最终把策略部署到 StackForce Mini 双轮足上。
> 节奏：每天约 2 小时，全程约 3–4 个月。

**结论先行**：从 **mjlab_upkie** 开始。它是现成的小型轮足 RL 项目，有预训练模型、键盘遥控和推扰测试，最适合做"改一处、看效果"的迭代实验。主线框架用 mjlab，Wheel-Legged-Gym（Isaac Gym）作参考。

**机器分工**：白天在 5090 上训练，晚上在家里的 3080 Ti 上分析；办公室 Windows 电脑只做远程操作；Thor 留着练部署。新硬件等阶段 D 结束再决定。

## 目录

| 文件 | 内容 |
|---|---|
| [notes/week01_lqr_to_bellman.md](notes/week01_lqr_to_bellman.md) | 第 1 周：从 LQR 到 Bellman 方程 |
| [notes/week02_policy_gradient_actor_critic.md](notes/week02_policy_gradient_actor_critic.md) | 第 2 周：策略梯度与 Actor-Critic |
| [code/week01_lqr_bellman.py](code/week01_lqr_bellman.py) | 第 1 周练习：值迭代 = Riccati 迭代，折扣因子 γ 的影响 |
| [code/week02_pg_lqr.py](code/week02_pg_lqr.py) | 第 2 周练习：三种策略梯度估计的噪声对比；用 Actor-Critic 学出 LQR 增益 |
| `html/` | 三份讲义的网页版（下载后用浏览器打开，排版和公式更完整） |

练习代码只依赖 numpy 和 scipy：`pip install numpy scipy`，然后 `python code/week01_lqr_bellman.py`。

---

## 1. 路线总览

| 阶段 | 主题 | 内容 | 时间 |
|---|---|---|---|
| A | 打地基 | RL 理论 + 工具链跑通 | 第 1–3 周 |
| B | 跑通轮足 | 用 Upkie 复现并自己训出策略 | 第 4 周 |
| C | 吃透 MDP | 通过消融实验理解每一项 | 第 5–7 周 |
| D | 鲁棒与执行器 | DR、延迟、舵机模型、sim2sim | 第 8–10 周 |
| E | Mini 实机 | 建模、辨识、ESP32 链路、上机 | 第 11 周起 |

## 2. 每个项目只负责一件事

| 项目 | 角色 | 什么时候打开 | 重点看什么 |
|---|---|---|---|
| **mjlab_upkie**（主线） | 主线练习对象 | 阶段 B 起一直用 | `*_env_cfg.py` 里的 obs、action、reward；预训练模型；`sim.py` 推扰测试 |
| mjlab 本体 | 框架 | 阶段 A 验证安装；之后查 API | manager 的组织方式：一个 term 怎么注册、怎么加权 |
| rsl_rl 的 `ppo.py` | 算法核心 | 第 3 周 | clip、GAE、KL 自适应学习率在代码里的位置 |
| legged_gym 原版 + Rudin 论文 | 思想来源 | 第 3–4 周 | DR、actuator network、地形课程为什么这样设计 |
| Wheel-Legged-Gym（Isaac Gym） | 轮足参考 | 阶段 C、E | 轮足特有的 reward 设计；VMC 怎么统一开链和闭链 |
| unitree_rl_gym 的 `deploy/` | 部署模板 | 阶段 D、E | 策略导出、sim2sim、实机循环的代码结构 |
| StackForce 固件 + 灯哥视频 | 实机接口和经典控制对照 | 阶段 E（可提前翻） | 传感器读取、电机和舵机指令在固件里的位置；原厂的 VMC/LQR |

## 3. 四台机器，各干一件事

| 机器 | 角色 | 装什么 | 注意 |
|---|---|---|---|
| 家里 3080 Ti（Ubuntu 24.04 双系统） | 分析和准备：play、`sim.py` 推扰测试、写结论、改配置；短的验证性训练 | mjlab（uv 环境）；Isaac Gym + Wheel-Legged-Gym（conda py3.8） | 唯一能跑 Isaac Gym 的机器；两套 Python 环境不要混用 |
| 5090 训练主机 | 白天跑完整训练、多个 seed | 只装 mjlab，环境放在自己账号的 home 目录 | 跑不了 Isaac Gym；不改驱动；跑之前先看 `nvidia-smi`，约好时间段 |
| 办公室 Windows 电脑 | 遥控器：远程启动训练、看曲线、改配置 | VS Code + Remote-SSH 插件；浏览器 | 本地跑不了 play；看动作用浏览器查看器或 NoMachine |
| Jetson Thor | 练部署：ONNX/TensorRT 推理、固定频率循环、sim2sim | JetPack 自带的 CUDA；项目放在独立 `.venv` | 不用来训练；不要动正在跑实时控制的那台 |

## 4. 同步工作流：同步代码和环境，不同步"训练到一半的进度"

每天的循环：**白天**在 5090 上跑完整训练；**晚上**在 3080 Ti 上 play、用 `sim.py` 做推扰测试、写结论、改好下一个实验的配置并 push，第二天直接跑。不要把同一次训练拆成白天一半、晚上一半。

**四条同步规则**

1. 代码用 git：一个实验一个分支。
2. 环境用 `uv.lock`：提交进仓库，两边 `uv sync` 后依赖版本一致。PyTorch 选 5090 能用的版本，它同样支持 3080 Ti。
3. 记录用 W&B（或 TensorBoard + 端口转发），给每个 run 打上机器名标签。
4. 只拷需要的 checkpoint。

**三个会造成差异的地方**

1. **并行环境数（影响最大）**：环境数变了，PPO 每轮的 batch 大小就变了。要互相比较的实验，两边都固定在 4096。
2. **结果不会逐位相同**：不同 GPU 的浮点运算顺序不同。看明显超出波动的差异；重要结论跑 2–3 个 seed。
3. **速度不同**：比较曲线时横轴用迭代次数，不要用墙钟时间。

**常用命令**

```bash
# 1. 登录 5090 主机，在 tmux 里训练（断网也不会中断）
ssh 你的用户名@训练主机
tmux new -s train
cd mjlab_upkie && uv sync
uv run train Mjlab-Velocity-Upkie --env.scene.num-envs 4096
# 按 Ctrl+B 再按 D 离开；回来时：tmux attach -t train

# 2. 在本地看 TensorBoard（Windows PowerShell 和 Linux 都一样）
#    先在 5090 上：tensorboard --logdir logs --port 6006
ssh -L 6006:localhost:6006 你的用户名@训练主机
#    然后浏览器打开 localhost:6006

# 3. 晚上把 checkpoint 拷回 3080 Ti（Windows 上用 scp 或 WinSCP）
rsync -av 你的用户名@训练主机:~/mjlab_upkie/logs/rsl_rl/upkie_velocity/ ./logs/rsl_rl/upkie_velocity/
uv run play Mjlab-Velocity-Upkie --checkpoint-file logs/rsl_rl/upkie_velocity/<日期>/model_xxx.pt
uv run python sim.py   # 键盘遥控 + 鼠标推扰测试
```

办公室 Windows 上推荐 VS Code + Remote-SSH：改配置、开终端、转发端口都在一个窗口里，文件直接在 Linux 上编辑，不会有 CRLF 换行符问题。不要用 `ssh -X` 转发 MuJoCo 窗口，会非常卡。

## 5. 五个阶段：每段都有验收标准

过了验收再进下一段。卡住时回到上一段补，而不是硬往前推。

### 阶段 A：打地基（第 1–3 周）

- 第 1 周：[从 LQR 到 Bellman 方程](notes/week01_lqr_to_bellman.md)，跑完值迭代练习。
- 第 2 周：[策略梯度与 Actor-Critic](notes/week02_policy_gradient_actor_critic.md)：advantage、GAE。
- 第 3 周：PPO。对照 rsl_rl 的 `ppo.py`，把每个超参数找到它在代码里的位置。
- 工具链：用 `uv run play Mjlab-Velocity-Upkie --agent zero` 和 `--agent random` 先跑起来。

**验收**：能用自己的话讲清楚 PPO 每一轮在做什么，Critic 学的是什么，clip 防止的是什么。

### 阶段 B：跑通轮足（第 4 周）

- play 预训练模型：`--checkpoint-file logs/rsl_rl/upkie_velocity/bests/default.pt`。
- 用 `uv run python sim.py` 键盘遥控，并用鼠标推它。
- 自己从头训练：`uv run train Mjlab-Velocity-Upkie --env.scene.num-envs 2048`。
- 打开 TensorBoard，认识总 reward、episode 长度、每个 reward 分项的曲线。

**验收**：自己训出的策略能跟踪速度指令，在 `sim.py` 里被推后能恢复，表现接近预训练模型。

### 阶段 C：吃透 MDP（第 5–7 周）

- 读 `*_env_cfg.py`，整理一张表：obs 每一项是什么、维度多少；action 控制哪些关节、scale 多大、腿和轮子分别是什么控制方式；每个 reward 项和它的权重。
- reward 消融：每次只去掉或缩放一项，比如 action_rate、跟踪项、姿态项。
- 超参实验：γ 0.99 对比 0.95；熵系数；并行环境数。
- 对照 Wheel-Legged-Gym 的 reward 设计。

**验收**：改任何一项之前，你都能大致预测曲线和行为会怎么变，而且大部分预测是对的。

### 阶段 D：鲁棒与执行器（第 8–10 周）

- DR 对照：关掉和打开推扰、摩擦、质量随机化，在同一组扰动下测试两个策略。
- 加执行器模型：给腿部 action 加延迟、一阶低通、限速，模拟 Mini 的舵机。先用原策略测，再带着这个模型重训。
- 加观测延迟和噪声，模拟 ESP32 串口通信。
- sim2sim：导出策略，在 `sim.py`（普通 MuJoCo、CPU）里加延迟再测。进阶可选：放到 Isaac Gym 里做跨引擎验证。

**验收**：带执行器模型和延迟重训的策略，在 sim2sim 里加了扰动依然稳定；能说清楚哪一项随机化对鲁棒性贡献最大。

### 阶段 E：Mini 实机（第 11 周起）

- 建模：为 Mini 写 MJCF。若腿是五连杆闭链，可在 MuJoCo 里用 equality 约束建闭链，或参考 Wheel-Legged-Gym 的 VMC，把腿抽象成虚拟腿长和腿角度。
- 辨识：用 TWIP 上的方法辨识轮电机的摩擦、deadzone，以及舵机的延迟和带宽。
- ESP32 链路：在原厂固件里加通信接口，固定频率收发状态和动作；策略先放在上位机跑。
- 上机顺序：只读传感器 → 支架上低增益 PD → 用 LQR 轮式平衡验证整条链路 → 支架上跑 RL 策略 → 落地。
- 第一个 RL 上机目标先简化：腿锁定，策略只控制轮子。跑通后再加入腿高调节。
- 在 Thor 上练推理部署：ONNX 导出、TensorRT 或 ONNX Runtime 推理、固定频率循环的延迟和抖动。

**验收**：Mini 用 RL 策略稳定平衡，并能跟踪遥控速度指令。

## 6. 硬件：现在不买，阶段 D 结束再定（预算上限 3000 元）

阶段 A 到 D 都在仿真里，和手上的硬件无关。到阶段 D 结束时才知道真正需要多大的力矩、多高的控制频率、能容忍多少延迟。

**Mini 不会白买**：阶段 E 的第一步，先做"腿锁定、RL 只控制轮子"的 sim2real，用最小代价把 ESP32 通信、延迟、执行器辨识这整条链路跑通。

**选腿部关节的硬标准**

- FOC 驱动，支持力矩控制或 MIT 模式的 PD 控制，带编码器反馈。
- 走 CAN 总线。
- 有现成可信的 URDF/MJCF，最好有人做过 RL sim2real。
- 固件开源，或者至少开放底层接口。

| 候选方向 | 优点 | 风险 |
|---|---|---|
| StackForce 大轮足 | 同一个生态，Mini 上的经验可以延续；关节是 FOC 电机，走 CAN，兼容 ROS 2 | 售价和关节型号待确认；未见公开的 RL sim2real 案例 |
| 自己搭，用 QDD 关节电机 | 性能最好 | 预算很紧（如达妙 DM-J4310 海外零售约 125 美元一个，4 个就接近或超过预算）；要自己做机械和建模 |
| 继续改 Mini（舵机换小电机） | 成本最低 | 小云台电机力矩可能不够，机械改动大，不推荐 |

## 7. 重点与可跳过

真正决定成败的，是 MDP 设计和执行器，不是算法。

**重点：一定要吃透**

- **reward 分项曲线**：只看总 reward 会被骗。
- **obs 和 action 的定义**：obs 里有没有真机拿不到的量；action 的 scale、PD 增益、默认姿态。
- **控制频率和 decimation**：Mini 尺寸小、动态快，可能需要比 50Hz 更高。
- **domain randomization**：用实测参数来定范围。
- **执行器建模和延迟**：舵机和通信延迟是 Mini sim2real 的头号风险。
- **termination 条件**：它会悄悄影响策略学到的行为。

**可以先跳过**

- 网络结构；细抠 PPO 超参；复杂地形和地形课程；视觉和相机渲染；动作模仿任务、多 GPU 训练；阶段 D 验收前换框架或追新算法。

## 8. 每个实验都走同一个循环

开分支 → 写预测 → 只改一处 → 训练（放后台，同时读代码）→ 看三样（总曲线、分项曲线、play 行为）→ 写结论。

**实验记录模板**（放在每个实验分支的 `NOTES.md`）：

```markdown
## 实验 B2-xx：（一句话说明改了什么）
分支：exp/b2-xx
基线：upkie_velocity/bests/default.pt 或 上一个实验的 run 名
机器：5090 / 3080 Ti
num_envs：4096（要比较的实验必须一致）
seed：
mjlab 版本：

### 改动（只改一个变量）
- 文件：src/mjlab_upkie/tasks/xxx_env_cfg.py
- 改了：xxx 从 a 改成 b

### 跑之前的预测
- 总 reward 会：
- 哪条分项曲线变化最大：
- play 时行为会：

### 结果
- 训练迭代数 / 用时：
- 总 reward、episode 长度（对比基线）：
- 分项曲线的变化：
- play / sim.py 推扰测试观察：

### 结论
- 预测对了吗？哪里错了，为什么：
- 下一个实验想改什么：
```

## 9. 开始前要知道的几件事

- **mjlab_upkie 是社区项目**。README 没写 obs、action、reward 的细节，作者也还没把速度策略部署到真机上。自己读 `*_env_cfg.py` 整理 MDP，本身就是阶段 C 最好的练习，但它不能作为"sim2real 一定能成"的证据。
- **Upkie 和 Mini 结构不同**。Upkie 是开链腿、电机驱动；Mini 的腿用舵机驱动。所以阶段 E 不是简单换个模型。
- **Isaac Gym 只能在 3080 Ti 上跑**。5090 和 Thor 都是 Blackwell 架构，Isaac Gym 的 PhysX 库不支持。
- **两套 Python 环境分开**。Isaac Gym 用 conda 的 py3.8；mjlab 用 `uv` 自建的 `.venv`。跑 mjlab 前先 `conda deactivate`。
- **mjlab 还在快速迭代**。以所装版本的文档和源码为准，每个实验分支记下 mjlab 版本号。
- **训练放后台，时间用来读代码**。
