"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    ts = log.lidar["scan_stamp"][cen["scan_id"]]
    lm = (ts >= t0) & (ts <= t1)
    cam = log.camera
    cm = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    ids = np.intersect1d(cen["pole_id"][lm], cam["pole_id"][cm])
    c = np.array([cen["c_L"][lm & (cen["pole_id"] == i)].mean(axis=0) for i in ids])
    uv = np.array([[cam[k][cm & (cam["pole_id"] == i)].mean() for k in ("u", "v")] for i in ids])
    p = frames.transform(frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]), c)
    diff = camera.project(calib["K"], p)[0] - uv
    return dict(pole_id=ids, Z=p[:, 2], du=diff[:, 0], dv=diff[:, 1], c_L=c, uv_cam=uv)


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z = np.asarray(Z, float)
    if np.unique(Z).size < 2:
        raise ValueError("Need distinct depths")
    a, b = np.linalg.lstsq(np.column_stack([np.ones(len(Z)), 1 / Z]), du, rcond=None)[0]
    d = b / f
    return dict(a_px=float(a), b_px_m=float(b), theta_deg=float(np.degrees(np.arctan(a / f))),
                d_m=float(d), kind="rotation" if abs(d) < .01 else "translation" if abs(a) < 1 else "both")


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    r = pole_residuals(log, calib)
    if init is None:
        init = classify_offset(r["Z"], r["du"], np.asarray(calib["K"])[0, 0])
    base = np.asarray(calib["T_B_L"], float)
    def candidate(theta, d):
        return frames.make_T(frames.rot_z(np.radians(theta)) @ base[:3, :3], base[:3, 3] + [0, d, 0])
    def cost(T):
        p = frames.transform(frames.lidar_to_camera_T(T, calib["T_B_C"]), r["c_L"])
        return camera.reprojection_rmse(r["uv_cam"], camera.project(calib["K"], p)[0])
    theta, d = init["theta_deg"], init["d_m"]
    for st, sd in ((span_deg / 15, span_m / 15), (span_deg / 150, span_m / 150)):
        best = min((cost(candidate(th, dd)), th, dd) for th in theta + np.arange(-15, 16) * st
                   for dd in d + np.arange(-15, 16) * sd)
        _, theta, d = best
    corrected = dict(calib)
    corrected["T_B_L"] = candidate(theta, d)
    return corrected, dict(theta_deg=float(theta), d_m=float(d), rms_before_px=cost(base), rms_after_px=best[0])
