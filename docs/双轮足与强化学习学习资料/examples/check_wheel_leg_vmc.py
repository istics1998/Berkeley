"""检查虚拟腿力映射是否等于 [phi0, L0] 运动学雅可比的转置。
运行：python3 docs/双轮足与强化学习学习资料/examples/check_wheel_leg_vmc.py
只验证同一几何分支、同一坐标约定下的数学关系，不验证实物接线或电机方向。
"""
import numpy as np


def kinematics(q, l5):
    l1 = l4 = 0.1785
    l2 = l3 = 0.2125
    p1, p4 = q
    b = l1 * np.array([np.cos(p1), np.sin(p1)])
    d = np.array([l5, 0.0]) + l4 * np.array([np.cos(p4), np.sin(p4)])
    v = d - b
    aa, bb = 2 * l2 * v
    cc = l2**2 + v @ v - l3**2
    disc = aa**2 + bb**2 - cc**2
    if disc <= 0:
        raise ValueError('不可达或接近分支退化，不用于本例微分')
    p2 = 2 * np.arctan2(bb + np.sqrt(disc), aa + cc)
    c = b + l2 * np.array([np.cos(p2), np.sin(p2)])
    p3 = np.arctan2((c - d)[1], (c - d)[0])
    r = c - np.array([l5 / 2, 0.0])
    y = np.array([np.arctan2(r[1], r[0]), np.linalg.norm(r)])
    return y, p2, p3


def original_force_map(q, l5):
    (p0, length), p2, p3 = kinematics(q, l5)
    p1, p4 = q
    den = np.sin(p3 - p2)
    a = 0.1785 * np.sin(p1 - p2) / den
    b = 0.1785 * np.sin(p3 - p4) / den
    return np.array([
        [a * np.cos(p0 - p3) / length, a * np.sin(p0 - p3)],
        [b * np.cos(p0 - p2) / length, b * np.sin(p0 - p2)],
    ])


def main():
    count = 0
    worst = 0.0
    rng = np.random.default_rng(2026)
    for l5 in (0.0, 0.05):
        for _ in range(50):
            q = rng.uniform([1.9, 0.4], [2.7, 1.1])
            expected = original_force_map(q, l5)
            for eps in (1e-5, 1e-6):
                jac = np.column_stack([
                    (kinematics(q + eps * e, l5)[0] - kinematics(q - eps * e, l5)[0]) / (2 * eps)
                    for e in np.eye(2)
                ])
                error = float(np.max(np.abs(expected - jac.T)))
                worst = max(worst, error)
                if not np.allclose(expected, jac.T, atol=1e-7, rtol=1e-6):
                    raise AssertionError((q, l5, eps, expected, jac.T))
            count += 1
    print(f'PASS: {count} configurations, 2 perturbation sizes; max absolute error = {worst:.3e}')
    print('Column order: [Tp, F]; task-coordinate order: [phi0, L0].')
    print('Not a validation of actuator direction, assembly branch, or the complete LQR model.')


if __name__ == '__main__':
    main()
