import numpy as np
from scipy.linalg import solve_discrete_are

# ---- 和第 1 周一样的双积分器, 50 Hz ----
dt = 0.02
A = np.array([[1, dt], [0, 1]]); B = np.array([[0], [dt]])
Q = np.diag([10.0, 1.0]);       R = np.array([[0.1]])
gamma, lam, sigma, T = 0.99, 0.95, 2.0, 150   # 折扣, GAE 的 λ, 探索噪声, 每回合步数

def rollout(K, N, rng):
    """N 个并行环境, 高斯策略 u = -Kx + σε"""
    x = rng.uniform(-1, 1, size=(N, 2))
    X, EPS, Rw = [], [], []
    for t in range(T):
        eps = rng.standard_normal(N)
        u = -(x @ K.T).ravel() + sigma * eps
        r = -(np.einsum('ni,ij,nj->n', x, Q, x) + R[0, 0] * u**2) * dt
        X.append(x); EPS.append(eps); Rw.append(r)
        x = x @ A.T + np.outer(u, B.ravel())
    return np.array(X), np.array(EPS), np.array(Rw)   # 形状 (T,N,2) (T,N) (T,N)

def reward_to_go(Rw):
    G = np.zeros_like(Rw); run = 0
    for t in reversed(range(T)):
        run = Rw[t] + gamma * run; G[t] = run
    return G

def feats(X):   # 二次型价值函数的特征: V(x) ≈ w·[x1², x1x2, x2², 1]
    return np.stack([X[..., 0]**2, X[..., 0]*X[..., 1], X[..., 1]**2, np.ones(X.shape[:2])], -1)

def fit_critic(X, G):   # Critic: 用最小二乘拟合 V(x), 和第 1 周拟合 H 是同一个思路
    F = feats(X).reshape(-1, 4)
    w, *_ = np.linalg.lstsq(F, G.reshape(-1), rcond=None)
    return lambda Xq: feats(Xq) @ w

def gae(Rw, Vs):
    Vnext = np.concatenate([Vs[1:], np.zeros_like(Vs[:1])])
    delta = Rw + gamma * Vnext - Vs                 # TD 误差
    A_ = np.zeros_like(Rw); run = 0
    for t in reversed(range(T)):
        run = delta[t] + gamma * lam * run; A_[t] = run
    return A_

def grad(X, EPS, Psi):
    # ∇_K log π = -(ε/σ) xᵀ, 策略梯度 = E[∇log π · Ψ]
    return -np.einsum('tn,tni->i', EPS * Psi, X)[None, :] / (sigma * X.shape[0] * X.shape[1])

def estimators(K, N, rng):
    X, EPS, Rw = rollout(K, N, rng)
    G = reward_to_go(Rw)
    out = {"REINFORCE": grad(X, EPS, G),
           "加 baseline": grad(X, EPS, G - G.mean(axis=1, keepdims=True))}
    V = fit_critic(X, G)
    out["Actor-Critic (GAE)"] = grad(X, EPS, gae(Rw, V(X)))
    return out

# ---- 实验 1: 固定一个不好的增益, 比较三种梯度估计的噪声 ----
rng = np.random.default_rng(0)
K0 = np.array([[3.0, 2.0]])
ref = estimators(K0, 20000, rng)["加 baseline"]   # 大批量 + baseline: 无偏, 当作"真实梯度"
ref_dir = ref / np.linalg.norm(ref)
print("实验 1: 在 K0 = [3, 2] 处, 每批 64 个环境, 重复 100 次")
for name in ["REINFORCE", "加 baseline", "Actor-Critic (GAE)"]:
    gs = np.array([estimators(K0, 64, rng)[name].ravel() for _ in range(100)])
    cos = (gs @ ref_dir.ravel()) / np.linalg.norm(gs, axis=1)
    print(f"  {name:<20} 与真实梯度方向的平均余弦相似度 = {cos.mean():.2f}   方向对(>0)的比例 = {(cos > 0).mean():.0%}")

# ---- 实验 2: 用 Actor-Critic 把 K 训练出来, 和 Riccati 的答案比较 ----
s = np.sqrt(gamma)
K_star = np.linalg.solve(R + (s*B).T @ solve_discrete_are(s*A, s*B, Q, R) @ (s*B),
                         (s*B).T @ solve_discrete_are(s*A, s*B, Q, R) @ (s*A))
K = np.array([[1.0, 1.0]]); m = np.zeros_like(K); v = np.zeros_like(K)
print("\n实验 2: 从 K = [1, 1] 开始训练, 每轮 256 个并行环境")
for it in range(1, 1001):
    g = estimators(K, 256, rng)["Actor-Critic (GAE)"]
    m = 0.9*m + 0.1*g; v = 0.999*v + 0.001*g**2          # Adam
    K = K + 0.1 * (m/(1-0.9**it)) / (np.sqrt(v/(1-0.999**it)) + 1e-8)
    if it in (1, 100, 300, 600, 1000):
        print(f"  第 {it:>3} 轮  K = {K.round(2)}")
print(f"  Riccati (γ=0.99) 给出的最优 K = {K_star.round(2)}")
