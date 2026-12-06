"""
2D point-to-point ICP (report section 4.1.1 - 4.1.3), free of any ROS dependency
so the mapping node, the localisation node and the offline tests share one
implementation.

For associated, centred point pairs (p_i from the scan, q_i from the map) the
optimal rotation comes from the SVD of the cross-covariance

        K = sum_i w_i (p_i - mu_p)(q_i - mu_q)^T ,   U S V^T = K
        R = V diag(1, det(V U^T)) U^T ,              t = mu_q - R mu_p

and the correspondences are re-estimated (nearest neighbour) until the
transform stops changing.
"""
from collections import namedtuple

import numpy as np
from scipy.spatial import cKDTree

IcpResult = namedtuple(
    'IcpResult',
    ['x', 'y', 'theta', 'cov', 'fitness', 'n_inliers', 'rmse', 'converged', 'R', 't', 'iterations'])


def rot2d(theta: float) -> np.ndarray:
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])


def huber_weights(residuals: np.ndarray, delta: float) -> np.ndarray:
    w = np.ones_like(residuals)
    outlier = residuals > delta
    w[outlier] = delta / residuals[outlier]
    return w


def _distance_schedule(coarse: float, fine: float):
    """Correspondence gates from coarse to fine (halving), always ending on `fine`."""
    gates = []
    d = max(coarse, fine)
    while d > fine * 1.01:
        gates.append(d)
        d *= 0.5
    gates.append(fine)
    return gates


def best_rigid_transform(p: np.ndarray, q: np.ndarray, w: np.ndarray):
    """Weighted least-squares R, t with  R p_i + t ~ q_i  (Kabsch / SVD)."""
    W = w.sum()
    p_mean = (p * w[:, None]).sum(axis=0) / W
    q_mean = (q * w[:, None]).sum(axis=0) / W
    P = p - p_mean
    Q = q - q_mean
    K = (P * w[:, None]).T @ Q
    U, _, Vt = np.linalg.svd(K)
    D = np.diag([1.0, np.linalg.det(Vt.T @ U.T)])      # keeps R in SO(2) (no reflection)
    R = Vt.T @ D @ U.T
    t = q_mean - R @ p_mean
    return R, t


def icp_2d(src: np.ndarray, dst_tree, dst: np.ndarray = None, init_xytheta=(0.0, 0.0, 0.0),
           max_iterations: int = 40, tolerance: float = 1e-5,
           max_corr_dist: float = 0.1, coarse_corr_dist: float = None,
           robust_delta: float = 0.05, min_inliers: int = 15,
           noise_floor: float = 0.01) -> IcpResult:
    """
    Align `src` (scan points in the robot frame) onto the map.

    dst_tree          : cKDTree of the map points (build it once per map, not once per scan)
    init_xytheta      : initial guess of the robot pose in the map frame
    max_corr_dist     : final correspondence gate [m]
    coarse_corr_dist  : first correspondence gate [m]; the gate is halved until it reaches
                        max_corr_dist.  A single tight gate (the original 0.1 m) leaves ICP
                        without correspondences as soon as the guess is ~0.1 m / a few degrees
                        off, which is exactly when a correction is needed.

    Returns an IcpResult; (x, y, theta) is the pose of the robot in the map frame
    (equivalently the transform taking scan points into the map), `cov` its 3x3
    Gauss-Newton covariance.
    """
    if dst is None:
        dst = dst_tree.data
    x0, y0, th0 = (float(v) for v in init_xytheta)
    fail = IcpResult(x0, y0, th0, np.eye(3) * 1e3, 0.0, 0, float('inf'), False,
                     rot2d(th0), np.array([x0, y0]), 0)

    if src is None or len(src) < min_inliers or dst is None or len(dst) < min_inliers:
        return fail
    if not np.all(np.isfinite(init_xytheta)):
        return fail

    R = rot2d(th0)
    t = np.array([x0, y0])
    gates = _distance_schedule(coarse_corr_dist if coarse_corr_dist else max_corr_dist, max_corr_dist)

    converged = False
    iterations = 0
    for gi, gate in enumerate(gates):
        last_stage = gi == len(gates) - 1
        stage_converged = False
        for _ in range(max_iterations):
            iterations += 1
            transformed = src @ R.T + t
            dists, idx = dst_tree.query(transformed, k=1)
            mask = dists < gate
            if int(mask.sum()) < min_inliers:
                break

            p = transformed[mask]
            q = dst[idx[mask]]
            w = huber_weights(dists[mask], robust_delta)
            dR, dt = best_rigid_transform(p, q, w)

            # compose the increment into the running estimate
            R = dR @ R
            t = dR @ t + dt

            # converged when the increment itself is negligible (an rmse-difference test
            # can stop on a plateau while the pose is still sliding along a wall)
            dth = abs(np.arctan2(dR[1, 0], dR[0, 0]))
            if np.hypot(dt[0], dt[1]) < tolerance and dth < tolerance:
                stage_converged = True
                break
        if last_stage:
            converged = stage_converged

    theta = float(np.arctan2(R[1, 0], R[0, 0]))
    R = rot2d(theta)                               # re-orthonormalise after many products
    x, y = float(t[0]), float(t[1])

    # ---- quality + Gauss-Newton covariance at the solution ----
    transformed = src @ R.T + t
    dists, idx = dst_tree.query(transformed, k=1)
    mask = dists < max_corr_dist
    n_inliers = int(mask.sum())
    if n_inliers < min_inliers:
        return IcpResult(x, y, theta, np.eye(3) * 1e3, n_inliers / max(len(src), 1), n_inliers,
                         float('inf'), False, R, t, iterations)

    res = transformed[mask] - dst[idx[mask]]
    rmse = float(np.sqrt(np.mean(np.sum(res ** 2, axis=1))))
    fitness = n_inliers / len(src)

    # residual r_i = R p_i + t - q_i ;  d r_i/d(x, y, theta) = [ I | dR/dtheta p_i ]
    px, py = src[mask, 0], src[mask, 1]
    c, s = np.cos(theta), np.sin(theta)
    jx = -s * px - c * py
    jy = c * px - s * py
    H = np.array([
        [n_inliers, 0.0, jx.sum()],
        [0.0, n_inliers, jy.sum()],
        [jx.sum(), jy.sum(), (jx * jx + jy * jy).sum()],
    ])
    # per-coordinate residual variance; never below the sensor noise, otherwise a
    # lucky near-perfect match reports a covariance of ~0 and the EKF locks onto it
    sigma2 = max(0.5 * rmse ** 2, noise_floor ** 2)
    try:
        cov = sigma2 * np.linalg.inv(H)
    except np.linalg.LinAlgError:
        cov = np.eye(3) * 1e3
        converged = False
    cov = 0.5 * (cov + cov.T)

    return IcpResult(x, y, theta, cov, fitness, n_inliers, rmse, converged, R, t, iterations)


def build_tree(points: np.ndarray):
    return cKDTree(points)
