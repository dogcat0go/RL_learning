import numpy as np
from scipy.linalg import solve_discrete_are

dt = 0.02                                   # 50 Hz, 和 legged_gym 的策略频率一样
A = np.array([[1, dt], [0, 1]])             # 双积分器: 位置 + 速度
B = np.array([[0], [dt]])
Q = np.diag([10.0, 1.0])                    # 状态代价
R = np.array([[0.1]])                       # 控制代价

# 1) 标准答案: 直接解离散 Riccati 方程
P_dare = solve_discrete_are(A, B, Q, R)

# 2) 值迭代 = 反复套 Bellman 方程, 从 V(x)=0 (P=0) 开始
def value_iteration(A, B, Q, R, tol=1e-10, max_iter=100000):
    P = np.zeros_like(A)
    for i in range(max_iter):
        K = np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)   # 贪心策略 u = -Kx
        P_new = Q + A.T @ P @ (A - B @ K)                  # Bellman 回代
        if np.max(np.abs(P_new - P)) < tol:
            return P_new, K, i
        P = P_new
    return P, K, max_iter

P_vi, K_vi, n = value_iteration(A, B, Q, R)
print(f"值迭代 {n} 次收敛, 与 DARE 一致: {np.allclose(P_vi, P_dare, rtol=1e-6)}")
print("K =", K_vi.round(3))

# 3) 折扣 gamma: 等价于把 A, B 都乘 sqrt(gamma)
for g in [1.0, 0.99, 0.9]:
    s = np.sqrt(g)
    P_g, K_g, _ = value_iteration(s * A, s * B, Q, R)
    poles = np.abs(np.linalg.eigvals(A - B @ K_g))
    print(f"gamma={g:<5} K={K_g.round(2)}  闭环极点模={poles.round(4)}")
