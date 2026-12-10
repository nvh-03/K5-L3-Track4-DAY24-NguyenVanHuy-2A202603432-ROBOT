"""Lời giải hợp nhất cảm biến và dự đoán trong mô phỏng 2D.

Đơn vị: mét, giây, radian. Mỗi thân hàm trong khối TODO được thay bằng
``NotImplementedError`` khi tạo bản học viên; các hàm vẫn nhập được độc lập.
"""
from __future__ import annotations

import numpy as np

from .world import hungarian_numpy, odom_cov, wrap

__all__ = [
    "ekf_predict", "beacon_update", "nis_statistic", "nees_statistic", "fuse_gyro",
    "interpolate_pose", "estimate_time_offset", "gate_and_associate", "predict_cv",
    "estimate_turn_rate", "predict_ctrv", "predict_static", "prediction_metrics",
    "innovation_whiteness", "cusum", "diagnose", "ci_heading", "retrodict", "cusum_delay",
]


def ekf_predict(x, P, ds, dtheta, cov=None):
    """Dự đoán pose Euler: tịnh tiến theo hướng đầu bước, sau đó quay.

    ``cov`` là hiệp phương sai 2×2 của (Δs, Δθ); mặc định dùng mô hình
    phương sai tăng theo quãng đường và góc quay trong ``world.odom_cov``.
    Trả pose và hiệp phương sai mới, không thay đổi đầu vào.
    """
    # BEGIN TODO 1
    x = np.asarray(x, dtype=float)
    P = np.asarray(P, dtype=float)
    Q = odom_cov(ds, dtheta) if cov is None else np.asarray(cov, dtype=float)
    c, s = np.cos(x[2]), np.sin(x[2])
    # Mô hình chuyển động: đi Δs theo hướng θ ở đầu bước, rồi quay Δθ.
    x_new = x + np.array([ds * c, ds * s, dtheta])
    x_new[2] = float(wrap(x_new[2]))
    # Jacobian theo trạng thái (F) và theo nhiễu gia số (Δs, Δθ) (G).
    F = np.array([[1.0, 0.0, -ds * s],
                  [0.0, 1.0, ds * c],
                  [0.0, 0.0, 1.0]])
    G = np.array([[c, 0.0],
                  [s, 0.0],
                  [0.0, 1.0]])
    P_new = F @ P @ F.T + G @ Q @ G.T
    P_new = 0.5 * (P_new + P_new.T)  # khử bất đối xứng do sai số làm tròn
    return x_new, P_new
    # END TODO 1


def beacon_update(x, P, z, beacon, R):
    """Cập nhật range–bearing tới beacon, wrap innovation và dùng dạng Joseph.

    Trả ``(x_mới, P_mới, innovation, S)``; không thực hiện gating để NIS
    còn phản ánh cả các innovation lớn. Beacon trùng pose không có bearing.
    """
    # BEGIN TODO 2
    x = np.asarray(x, dtype=float)
    P = np.asarray(P, dtype=float)
    z = np.asarray(z, dtype=float)
    beacon = np.asarray(beacon, dtype=float)
    R = np.asarray(R, dtype=float)
    dx, dy = beacon[0] - x[0], beacon[1] - x[1]
    q = dx * dx + dy * dy
    r = np.sqrt(q)
    if r < 1e-9:
        # Beacon trùng vị trí robot: bearing không xác định, Jacobian suy biến.
        # Bỏ qua cập nhật, chỉ trả innovation cự ly để không làm hỏng trạng thái.
        nu = np.array([z[0] - r, 0.0])
        return x.copy(), P.copy(), nu, R.copy()
    z_hat = np.array([r, float(wrap(np.arctan2(dy, dx) - x[2]))])
    nu = z - z_hat
    nu[1] = float(wrap(nu[1]))  # innovation bearing phải nằm trên cung ngắn
    H = np.array([[-dx / r, -dy / r, 0.0],
                  [dy / q, -dx / q, -1.0]])
    S = H @ P @ H.T + R
    S = 0.5 * (S + S.T)
    # K = P Hᵀ S⁻¹, giải hệ thay vì nghịch đảo trực tiếp cho ổn định số.
    K = np.linalg.solve(S, H @ P).T
    x_new = x + K @ nu
    x_new[2] = float(wrap(x_new[2]))
    # Dạng Joseph: giữ P đối xứng, nửa xác định dương kể cả khi K không tối ưu.
    A = np.eye(3) - K @ H
    P_new = A @ P @ A.T + K @ R @ K.T
    P_new = 0.5 * (P_new + P_new.T)
    return x_new, P_new, nu, S
    # END TODO 2


def nis_statistic(nu, S):
    """Tính νᵀS⁻¹ν; bearing của innovation đã được wrap ở bước cập nhật."""
    # BEGIN TODO 2
    nu = np.asarray(nu, dtype=float)
    return float(nu @ np.linalg.solve(np.asarray(S, dtype=float), nu))
    # END TODO 2


def nees_statistic(error, P):
    """Tính NEES pose ba chiều sau khi đưa sai số hướng về [−π, π)."""
    # BEGIN TODO 2
    e = np.array(error, dtype=float)  # bản sao, không sửa đầu vào
    e[2] = float(wrap(e[2]))
    return float(e @ np.linalg.solve(np.asarray(P, dtype=float), e))
    # END TODO 2


def fuse_gyro(odom, gyro, use_gyro=True):
    """Giữ Δs bánh xe, tích phân gyro nội suy trên mỗi khoảng [t−dt, t].

    Tích phân hình thang dùng các mẫu ở trong khoảng và hai đầu nội suy.
    Phương sai được truyền qua trọng số của chính các mẫu gyro độc lập,
    kể cả khi hai đầu dùng chung một mẫu. ``use_gyro=False`` sao chép odometry.
    """
    # BEGIN TODO 3
    def copy_step(o):
        out = dict(o)
        out["cov"] = np.array(o["cov"], dtype=float, copy=True)
        return out

    if not use_gyro:
        return [copy_step(o) for o in odom]

    gt = np.asarray(gyro["t"], dtype=float)
    rate = np.asarray(gyro["rate"], dtype=float)
    var = float(gyro["variance"])
    n = len(gt)

    def interp_weights(tau):
        """Rate nội suy tại tau = tổ hợp tuyến tính của các mẫu (kẹp ngoài miền)."""
        if n == 1:
            return {0: 1.0}
        j = int(np.clip(np.searchsorted(gt, tau, side="right") - 1, 0, n - 2))
        span = gt[j + 1] - gt[j]
        a = 0.0 if span <= 0 else float(np.clip((tau - gt[j]) / span, 0.0, 1.0))
        return {j: 1.0 - a, j + 1: a}

    result = []
    for o in odom:
        b = float(o["t"])
        a = b - float(o["dt"])
        # Các nút: đầu a, mẫu gyro nằm hẳn trong (a, b), cuối b.
        lo = np.searchsorted(gt, a, side="right")
        hi = np.searchsorted(gt, b, side="left")
        nodes = [(a, interp_weights(a))]
        nodes += [(float(gt[k]), {int(k): 1.0}) for k in range(lo, hi)]
        nodes.append((b, interp_weights(b)))
        # Hình thang: Σ ½·(τ_{k+1} − τ_k)·(ω_k + ω_{k+1}); gom trọng số theo mẫu gốc.
        weights = {}
        for (t0, w0), (t1, w1) in zip(nodes[:-1], nodes[1:]):
            half = 0.5 * (t1 - t0)
            for w in (w0, w1):
                for idx, wt in w.items():
                    weights[idx] = weights.get(idx, 0.0) + half * wt
        idx = np.fromiter(weights.keys(), dtype=int)
        wts = np.fromiter(weights.values(), dtype=float)
        dtheta = float(wts @ rate[idx])
        # Các mẫu gyro độc lập cùng phương sai → Var(Δθ) = σ²·Σ w_i².
        var_dtheta = var * float(wts @ wts)
        new = copy_step(o)
        new["dtheta"] = dtheta
        new["cov"] = np.array([[float(new["cov"][0, 0]), 0.0],
                               [0.0, var_dtheta]])
        result.append(new)
    return result
    # END TODO 3


def interpolate_pose(times, poses, t, nearest=False):
    """Nội suy vị trí tuyến tính, hướng theo cung ngắn; kẹp ngoài miền.

    ``nearest=True`` chọn mẫu gần nhất; khi bằng nhau chọn mẫu trước.
    """
    # BEGIN TODO 4
    times = np.asarray(times, dtype=float)
    poses = np.asarray(poses, dtype=float)
    t = float(t)
    # Kẹp ngoài miền: không ngoại suy.
    if t <= times[0]:
        return poses[0].copy()
    if t >= times[-1]:
        return poses[-1].copy()
    i = int(np.searchsorted(times, t, side="right") - 1)  # times[i] ≤ t < times[i+1]
    j = i + 1
    if nearest:
        # Hoà khoảng cách thì chọn mẫu trước (dấu ≤).
        return poses[i].copy() if t - times[i] <= times[j] - t else poses[j].copy()
    span = times[j] - times[i]
    if span <= 0:
        return poses[i].copy()
    a = (t - times[i]) / span
    out = poses[i] + a * (poses[j] - poses[i])           # vị trí: nội suy tuyến tính
    dtheta = float(wrap(poses[j, 2] - poses[i, 2]))       # hướng: đi theo cung ngắn
    out[2] = float(wrap(poses[i, 2] + a * dtheta))
    return out
    # END TODO 4


def estimate_time_offset(data, taus=None):
    """Quét τ từ 0 đến 200 ms, trừ τ khỏi timestamp LiDAR và chấm NIS.

    Chỉ dùng odometry, beacon đã biết và số đo trước giây 18 của lượt 60 s,
    trước cửa sổ lỗi giữa lượt chạy và gồm lượt rẽ đầu để nhận dạng offset.
    Mỗi ứng viên chạy lại EKF tại thời điểm scan,
    chọn NIS trung bình nhỏ nhất (không gating). NIS/dof gần 1 dùng để
    kiểm nhất quán; chọn theo khoảng cách tới 1 có thể chọn sai offset khi
    nhiễu hữu hạn làm mọi ứng viên có NIS/dof dưới 1. Khác cách chọn
    «bản đồ sắc nét nhất» của ``time_offset.py`` đếm ô bị chiếm, cách này
    cần beacon và mô hình hiệp phương sai nhưng không cần dựng bản đồ.
    Không đọc ground truth, nhãn lỗi hoặc offset ẩn.
    """
    # BEGIN TODO 4
    t_max = 18.0  # chỉ dùng đoạn đầu: trước cửa sổ lỗi, đã có lượt rẽ đầu
    if taus is None:
        taus = np.linspace(0.0, 0.2, 21)  # bước 10 ms
    taus = np.asarray(taus, dtype=float)
    odom = [o for o in fuse_gyro(data["odom"], data["gyro"], use_gyro=True)
            if o["t"] <= t_max + 1e-9]
    if not odom or not len(taus):
        return 0.0
    t_end = odom[-1]["t"]
    beacons = np.asarray(data["beacons"], dtype=float)

    def mean_nis(tau):
        # Timestamp LiDAR = thời điểm quét thật + offset → thời điểm thật = t − τ.
        scans = sorted(((float(s["t"]) - tau, k) for k, s in enumerate(data["scans"])
                        if 0.0 <= float(s["t"]) - tau <= t_end))
        x = np.array(data["initial_pose"], dtype=float)
        P = np.array(data["initial_cov"], dtype=float)
        total, count, j = 0.0, 0, 0
        for o in odom:
            cursor = o["t"] - o["dt"]
            # Chia gia số odometry tại thời điểm scan để dự đoán đúng tới lúc đo.
            while j < len(scans) and scans[j][0] <= o["t"] + 1e-10:
                st, k = scans[j]
                j += 1
                if st + 1e-9 < cursor:
                    continue
                frac = (st - cursor) / o["dt"]
                if frac > 0:
                    x, P = ekf_predict(x, P, o["ds"] * frac, o["dtheta"] * frac, o["cov"] * frac)
                cursor = st
                scan = data["scans"][k]
                for bid, z in zip(scan["beacon_ids"], scan["z"]):
                    x, P, nu, S = beacon_update(x, P, z, beacons[int(bid)], scan["R"])
                    total += nis_statistic(nu, S)
                    count += 1
            frac = (o["t"] - cursor) / o["dt"]
            if frac > 0:
                x, P = ekf_predict(x, P, o["ds"] * frac, o["dtheta"] * frac, o["cov"] * frac)
        return total / count if count else np.inf

    scores = np.array([mean_nis(float(tau)) for tau in taus])
    return float(taus[int(np.argmin(scores))])
    # END TODO 4


def gate_and_associate(cost, gate=9.21):
    """Ghép track–detection bằng chi bình phương rồi Hungarian.

    ``cost`` là NIS; chỉ giá trị hữu hạn, không âm và ≤ ``gate`` được ghép.
    Dummy riêng cho mỗi hàng giúp tối đa số cặp hợp lệ trước khi giảm chi phí.
    Trả danh sách cặp chỉ số và hai danh sách chưa ghép, kể cả ma trận rỗng.
    """
    # BEGIN TODO 5
    c = np.array(cost, dtype=float).reshape(np.shape(cost))  # bản sao, không sửa đầu vào
    if c.ndim != 2:
        raise ValueError("cost phải là ma trận 2 chiều")
    n, m = c.shape
    valid = np.isfinite(c) & (c >= 0) & (c <= gate)
    if n == 0 or m == 0 or not valid.any():
        return [], list(range(n)), list(range(m))
    # Ma trận mở rộng n × (m + n): cột m+i là "dummy" riêng của hàng i (không ghép).
    # Chi phí dummy D lớn hơn tổng chi phí của mọi tập cặp hợp lệ, nên Hungarian
    # luôn ưu tiên thêm một cặp hợp lệ trước, rồi mới giảm tổng NIS.
    k = min(n, m)
    D = float(gate) * (k + 1) + 1.0
    forbidden = D * (n + 1) * 10.0  # cặp ngoài cổng: luôn tệ hơn dùng dummy
    big = np.full((n, m + n), forbidden)
    big[:, :m] = np.where(valid, c, forbidden)
    big[np.arange(n), m + np.arange(n)] = D
    rows, cols = hungarian_numpy(big)
    pairs = [(int(i), int(j)) for i, j in zip(rows, cols) if j < m and valid[i, j]]
    matched_r = {i for i, _ in pairs}
    matched_c = {j for _, j in pairs}
    unmatched_rows = [i for i in range(n) if i not in matched_r]
    unmatched_cols = [j for j in range(m) if j not in matched_c]
    return pairs, unmatched_rows, unmatched_cols
    # END TODO 5


def predict_cv(x4, times):
    """Dự đoán vị trí với trạng thái [x, y, vx, vy] và horizon tính bằng giây."""
    # BEGIN TODO 6
    x4 = np.asarray(x4, dtype=float)
    t = np.asarray(times, dtype=float).reshape(-1, 1)
    return x4[:2] + t * x4[2:4]  # p(t) = p₀ + v·t
    # END TODO 6


def estimate_turn_rate(history):
    """Ước lượng ω bằng hồi quy góc vận tốc đã unwrap của lịch sử track.

    Bỏ các mẫu đứng yên vì hướng của vận tốc gần không không xác định.
    """
    # BEGIN TODO 6
    min_speed = 0.1  # m/s: dưới mức này coi như đứng yên, hướng vận tốc là nhiễu
    ts, angles = [], []
    for t, x in history:
        x = np.asarray(x, dtype=float)
        if np.hypot(x[2], x[3]) >= min_speed:
            ts.append(float(t))
            angles.append(np.arctan2(x[3], x[2]))
    if len(ts) < 2:
        return 0.0
    ts = np.asarray(ts)
    ang = np.unwrap(np.asarray(angles))  # nối liền góc qua mốc ±π
    tc = ts - ts.mean()
    denom = float(tc @ tc)
    if denom <= 0:
        return 0.0
    # Hồi quy tuyến tính bình phương tối thiểu: độ dốc của góc theo thời gian = ω.
    return float(tc @ (ang - ang.mean()) / denom)
    # END TODO 6


def predict_ctrv(x4, times, omega=0.0):
    """Dự đoán quay đều; giới hạn ω→0 liên tục với mô hình CV."""
    # BEGIN TODO 6
    x4 = np.asarray(x4, dtype=float)
    t = np.asarray(times, dtype=float)
    vx, vy = x4[2], x4[3]
    w = float(omega)
    a = w * t
    if abs(w) < 1e-6:
        # Khai triển Taylor quanh ω = 0 để tránh chia gần 0; liên tục với CV.
        s_over_w = t - w * w * t**3 / 6.0        # sin(ωt)/ω
        c_over_w = w * t**2 / 2.0                # (1 − cos ωt)/ω
    else:
        s_over_w = np.sin(a) / w
        c_over_w = (1.0 - np.cos(a)) / w
    # Vận tốc quay đều: v(τ) = Rot(ωτ)·v₀; tích phân từ 0 đến t.
    px = x4[0] + vx * s_over_w - vy * c_over_w
    py = x4[1] + vx * c_over_w + vy * s_over_w
    return np.column_stack((px, py))
    # END TODO 6


def predict_static(x4, times):
    """Baseline giữ nguyên vị trí hiện tại ở mọi horizon."""
    # BEGIN TODO 6
    x4 = np.asarray(x4, dtype=float)
    n = np.asarray(times).size
    return np.tile(x4[:2], (n, 1))
    # END TODO 6


def prediction_metrics(pred, gt, miss_threshold=0.5):
    """Trả ADE, FDE và miss theo sai số cuối quỹ đạo vượt ngưỡng mét.

    Chấp nhận một quỹ đạo N×2 hoặc một lô B×N×2; kết quả lấy trung bình lô.
    """
    # BEGIN TODO 6
    pred = np.asarray(pred, dtype=float)
    gt = np.asarray(gt, dtype=float)
    if pred.shape != gt.shape:
        raise ValueError("pred và gt phải cùng kích thước")
    if pred.ndim == 2:
        pred, gt = pred[None], gt[None]          # đưa về lô B×N×2
    err = np.linalg.norm(pred - gt, axis=-1)     # B×N: sai số Euclid mỗi bước
    ade = err.mean(axis=1)                       # trung bình theo quỹ đạo
    fde = err[:, -1]                             # sai số tại điểm cuối
    miss = fde > miss_threshold                  # miss khi FDE vượt ngưỡng (nghiêm ngặt)
    return {"ade": float(ade.mean()), "fde": float(fde.mean()), "miss": float(miss.mean())}
    # END TODO 6


def innovation_whiteness(nu, max_lag=20):
    """Tự tương quan chuẩn hoá sau trừ trung bình, không gồm lag 0.

    Với vector innovation, mỗi kênh được chuẩn hoá riêng rồi lấy trung bình
    tương quan. Dải tham chiếu ±1,96/√N; FAIL khi ít nhất 4/20 lag vượt dải.
    Chuỗi hằng có tương quan bằng 0. Đây là kiểm tra mô phỏng, không là chứng
    minh độc lập thống kê cho dữ liệu đã qua gating.
    """
    # BEGIN TODO 7
    x = np.asarray(nu, dtype=float)
    if x.ndim == 1:
        x = x[:, None]
    x = x.reshape(len(x), -1)
    n = len(x)
    lags = int(max_lag)
    acf = np.zeros(lags)
    for ch in range(x.shape[1]):
        c = x[:, ch] - x[:, ch].mean()
        denom = float(c @ c)
        if denom <= 0:
            continue  # chuỗi hằng: tương quan bằng 0
        for k in range(1, lags + 1):
            if k < n:
                acf[k - 1] += float(c[:-k] @ c[k:]) / denom
    acf /= x.shape[1]  # trung bình tương quan của các kênh đã chuẩn hoá riêng
    band = 1.96 / np.sqrt(max(n, 1))
    outside = int(np.sum(np.abs(acf) > band))
    limit = max(1, int(np.ceil(lags * 4 / 20)))  # 4/20 lag
    return {"autocorrelation": acf, "band": float(band), "outside": outside,
            "fraction_outside": outside / lags if lags else 0.0, "fail": outside >= limit}
    # END TODO 7


def cusum(scores, nu=0.5, h=4.5):
    """CUSUM một phía g←max(0,g+s−ν); báo động tại mọi mẫu g>h."""
    # BEGIN TODO 7
    s = np.asarray(scores, dtype=float).ravel()
    g = np.zeros(len(s))
    acc = 0.0
    for k, value in enumerate(s):
        acc = max(0.0, acc + value - nu)
        g[k] = acc
    return {"g": g, "alarms": g > h}
    # END TODO 7


def diagnose(diag, method="cusum", h=4.5, window=20, return_trace=False):
    """Phân loại lỗi từ residual quan sát, không đọc nhãn hoặc ground truth.

    Ước lượng mức nền bằng median/MAD trong 10 giây đầu (tối đa 1/3 lượt).
    NIS cửa sổ dùng NIS beacon hai bậc tự do để báo động, rồi dùng residual
    chuẩn hoá để định vị cảm biến. CUSUM tích luỹ từng kênh residual.
    Onset là thời điểm báo động, không phải thời điểm lỗi thật.
    ``return_trace=True`` thêm các lần chuyển từ không báo sang báo của
    từng kênh, phục vụ đếm sự kiện báo giả thay vì chỉ đếm báo đầu tiên.
    """
    # BEGIN TODO 7
    channels = (("wheel_residual", "wheel_slip"),
                ("gyro_residual", "gyro_drift"),
                ("time_residual", "lidar_jump"))
    t = np.asarray(diag["t"], dtype=float)
    n = len(t)
    empty = {"fault": "none", "onset": None}
    if return_trace:
        empty["events"] = []
    if n == 0:
        return empty
    # Mức nền: 10 s đầu, tối đa 1/3 lượt chạy (luôn có ít nhất 1 mẫu).
    base = t <= t[0] + min(10.0, (t[-1] - t[0]) / 3.0)
    base[0] = True
    # Residual dùng dây cung 1 s nên L mẫu liền nhau tương quan mạnh; CUSUM chia
    # điểm cho L để mỗi giây đóng góp xấp xỉ một mẫu độc lập (không tích luỹ nhiễu tương quan).
    dt_med = float(np.median(np.diff(t))) if n > 1 else 1.0
    L = int(np.clip(round(1.0 / dt_med), 1, 50)) if dt_med > 0 else 1

    def robust_z(r):
        r = np.asarray(r, dtype=float)
        ref = base.copy()
        # Bỏ đoạn đầu bằng 0 do residual chưa đủ dây cung (không phải nhiễu thật).
        nz = np.flatnonzero(r != 0)
        if len(nz):
            trimmed = ref & (np.arange(n) >= nz[0])
            if trimmed.sum() >= 5:
                ref = trimmed
        med = np.median(r[ref])
        sigma = 1.4826 * np.median(np.abs(r[ref] - med))  # MAD → σ cho nhiễu Gauss
        sigma = max(sigma, 1e-6, 1e-3 * np.max(np.abs(r[ref])))  # tránh chia 0 khi nền phẳng
        return (r - med) / sigma

    z = np.array([robust_z(diag[key]) for key, _ in channels])  # 3 × n
    faults = [f for _, f in channels]

    def transitions(alarm):
        """Chỉ số các lần chuyển từ không báo sang báo."""
        alarm = np.asarray(alarm, bool)
        return np.flatnonzero(alarm & ~np.r_[False, alarm[:-1]])

    # CUSUM hai phía trên residual chuẩn hoá của từng kênh (lỗi có thể đổi dấu).
    # ν = 0,5σ: nằm giữa 0 và độ dịch nhỏ nhất cần bắt (bánh trượt ≈ 1,4σ).
    drift = 0.5
    # Kênh gyro: nhiễu odometry Δθ tăng theo tốc độ quay, mà 10 s nền chưa có lượt rẽ
    # gắt nên σ nền thấp hơn σ cả lượt ≈ 2 lần; nới σ gyro 2,5 lần để không báo giả khi rẽ.
    scale = {"wheel_slip": 1.0, "gyro_drift": 2.5, "lidar_jump": 1.0}
    stat = np.zeros((len(channels), n))
    alarms = np.zeros((len(channels), n), bool)
    for c in range(len(channels)):
        zc = z[c] / scale[faults[c]]
        if faults[c] != "lidar_jump":
            # Huber: gai ngắn (lúc rẽ) đóng góp tối đa 2σ, dịch kéo dài vẫn tích luỹ.
            # Kênh thời gian giữ nguyên: LiDAR nhảy chỉ là một xung đơn.
            zc = np.clip(zc, -2.0, 2.0)
        up = cusum(zc / L, nu=drift / L, h=h)
        down = cusum(-zc / L, nu=drift / L, h=h)
        stat[c] = np.maximum(up["g"], down["g"])
        alarms[c] = up["alarms"] | down["alarms"]

    events = []
    if method == "cusum":
        for c in range(len(channels)):
            for k in transitions(alarms[c]):
                events.append({"onset": float(t[k]), "fault": faults[c]})
        alarm_any = alarms.any(axis=0)
        if not alarm_any.any():
            return empty
        k = int(np.argmax(alarm_any))
        fault = faults[int(np.argmax(stat[:, k]))]  # kênh vượt ngưỡng mạnh nhất
    elif method in ("window", "nis"):
        nis = np.asarray(diag["nis"], dtype=float)
        w = max(1, int(window))
        # NIS trung bình trượt; median χ²₂ = 2·ln2, nâng ngưỡng nếu nền đã cao sẵn.
        scale = max(1.0, float(np.median(nis[base])) / (2 * np.log(2)))
        csum = np.r_[0.0, np.cumsum(nis)]
        idx = np.arange(n)
        lo = np.maximum(0, idx - w + 1)
        mean_nis = (csum[idx + 1] - csum[lo]) / (idx + 1 - lo)
        alarm = mean_nis > h * scale

        # Bằng chứng định vị: CUSUM trên |z| chưa nới σ và chưa cắt. NIS đã xác nhận
        # có lỗi, nên ở đây chỉ cần so kênh nào lệch nhiều nhất, không cần chống báo giả.
        evidence = np.array([cusum(np.abs(z[c]) / L, nu=0.75 / L, h=np.inf)["g"]
                             for c in range(len(channels))])

        def locate(k):
            # Định vị cảm biến: kênh có bằng chứng tích luỹ lớn nhất tại lúc báo.
            # Dùng CUSUM thay vì |z| tức thời để không quên xung ngắn (LiDAR nhảy một lần).
            return faults[int(np.argmax(evidence[:, k]))]

        for k in transitions(alarm):
            events.append({"onset": float(t[k]), "fault": locate(k)})
        if not alarm.any():
            return empty
        k = int(np.argmax(alarm))
        fault = locate(k)
    else:
        raise ValueError("method phải là 'cusum' hoặc 'window'/'nis'")
    result = {"fault": fault, "onset": float(t[k])}
    if return_trace:
        result["events"] = sorted(events, key=lambda e: e["onset"])
    return result
    # END TODO 7


def ci_heading(theta_a, var_a, theta_b, var_b):
    """Covariance intersection hai heading có tương quan chưa biết.

    Tối thiểu phương sai CI vô hướng chọn nguồn chính xác hơn; khi phương
    sai bằng nhau chọn trọng số 1/2. Nội suy góc theo cung ngắn qua ±π.
    """
    # BEGIN BONUS
    va, vb = float(var_a), float(var_b)
    if va <= 0 or vb <= 0:
        raise ValueError("Phương sai phải dương")
    # CI: 1/P = ω/Pa + (1−ω)/Pb. Với vô hướng, P(ω) đơn điệu nên cực tiểu ở biên:
    # ω=1 nếu A chính xác hơn, ω=0 nếu B chính xác hơn; bằng nhau → ω=1/2 (P = Pa).
    if np.isclose(va, vb):
        w = 0.5
    else:
        w = 1.0 if va < vb else 0.0
    P = 1.0 / (w / va + (1.0 - w) / vb)
    # Trung bình có trọng số trên cung ngắn: θ = θa + P(1−ω)/Pb · wrap(θb − θa).
    gain = P * (1.0 - w) / vb
    theta = float(wrap(theta_a + gain * float(wrap(theta_b - theta_a))))
    return theta, float(P)
    # END BONUS


def retrodict(x, P, z, H, R, F, Q):
    """Cập nhật số đo trễ của mô hình tuyến tính x_hiện=F x_cũ+w.

    Khôi phục moment cũ từ F,Q; dùng hiệp phương sai chéo F P_cũ Hᵀ
    để cập nhật trực tiếp trạng thái hiện tại. Cần F khả nghịch và P−Q PSD.
    """
    # BEGIN BONUS
    x = np.asarray(x, dtype=float)
    P = np.asarray(P, dtype=float)
    z = np.atleast_1d(np.asarray(z, dtype=float))
    H = np.atleast_2d(np.asarray(H, dtype=float))
    R = np.atleast_2d(np.asarray(R, dtype=float))
    F = np.asarray(F, dtype=float)
    Q = np.asarray(Q, dtype=float)
    # Khôi phục moment ở thời điểm đo: x_cũ = F⁻¹x, P_cũ = F⁻¹(P − Q)F⁻ᵀ.
    x_old = np.linalg.solve(F, x)
    Finv = np.linalg.inv(F)
    P_old = Finv @ (P - Q) @ Finv.T
    P_old = 0.5 * (P_old + P_old.T)
    S = H @ P_old @ H.T + R
    # Hiệp phương sai chéo giữa trạng thái hiện tại và số đo trễ: Cov(x, z) = F P_cũ Hᵀ.
    C = F @ P_old @ H.T
    K = np.linalg.solve(S, C.T).T
    x_new = x + K @ (z - H @ x_old)
    P_new = P - K @ S @ K.T
    P_new = 0.5 * (P_new + P_new.T)
    return x_new, P_new
    # END BONUS


def cusum_delay(slopes, seed=0):
    """Đo độ trễ CUSUM trên mô phỏng residual chuẩn hoá trôi tuyến tính.

    Lỗi bắt đầu ở 10 s, lấy mẫu 10 Hz trong 120 s; dùng chung nhiễu cho
    các dốc để so sánh công bằng. Không phát hiện trả độ trễ vô cực.
    """
    # BEGIN BONUS
    slopes = np.asarray(slopes, dtype=float)
    onset, rate, duration = 10.0, 10.0, 120.0
    t = np.arange(0.0, duration, 1.0 / rate)
    noise = np.random.default_rng(seed).normal(size=len(t))  # chung cho mọi dốc
    after = t >= onset
    delays, false_alarms = [], []
    for slope in slopes:
        # Residual chuẩn hoá: nhiễu N(0,1) + trôi tuyến tính slope (σ/s) từ onset.
        r = noise + slope * np.clip(t - onset, 0.0, None)
        # ν = 1σ, h = 4,5: với ν = 0,5 nhiễu trắng 10 Hz tự báo giả ~mỗi 30 s (ARL₀ ≈ 300
        # mẫu), khi đó "độ trễ" chỉ là báo giả; ν = 1σ cho ARL₀ hàng chục nghìn mẫu.
        alarms = cusum(r, nu=1.0, h=4.5)["alarms"]
        hit = np.flatnonzero(alarms & after)
        delays.append(float(t[hit[0]] - onset) if len(hit) else float("inf"))
        rise = alarms & ~np.r_[False, alarms[:-1]]
        false_alarms.append(int(np.sum(rise & ~after)))
    return {"slopes": slopes, "delay": np.asarray(delays), "false_alarms": np.asarray(false_alarms),
            "onset": onset, "rate_hz": rate, "duration": duration}
    # END BONUS
