#!/usr/bin/env python3
"""
Reproduce the quantitative results of
"Digital-Twin-Empowered Precision Robotic Assembly" from the supplementary data.

    python analysis/reproduce_results.py --data <path to Digital_Twin_Precision_Assembly_Supplementary_Data>

The script recomputes every pose metric (Tables 1-3, Section 4 percentages) and
the insertion / collision-monitoring outcomes (Table 4, Section 4.3) from the
per-reading and per-trial CSV files, then compares them with the values printed
in the manuscript. Any value that differs by more than the rounding of the
printed figure is flagged.

Metric definitions (Section 3.3):
  * RMSE_j = sqrt(mean(e_j^2)),  SD_j = population SD of e_j (1/N).
  * Combined position: RMSE / SD of the per-reading Euclidean translation error.
  * Combined rotation: RMSE / SD of the per-reading quaternion angular error.
    Orientations are Unity Euler angles (roll X, yaw Y, pitch Z); Unity's
    Quaternion.Euler(x, y, z) composes R = Ry(y) Rx(x) Rz(z).
  * Output rate: stored readings / final active acquisition time.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

# --------------------------------------------------------------------------- manuscript values

# Table 1: (camera-only, DT-referenced)
TABLE1 = {
    "fixed_pose_solar_cell":     dict(pos_rmse=("0.556", "0.314"), pos_sd=("0.229", "0.012"), rot_rmse=("29.885", "3.828"), rot_sd=("22.291", "0.075"), rate=("5.56", "0.88")),
    "fixed_pose_secondary_lens": dict(pos_rmse=("1.288", "0.486"), pos_sd=("0.490", "0.175"), rot_rmse=("28.522", "5.545"), rot_sd=("21.865", "1.361"), rate=("5.10", "1.07")),
    "fixed_pose_primary_lens":   dict(pos_rmse=("7.143", "1.570"), pos_sd=("4.072", "0.580"), rot_rmse=("41.096", "19.518"), rot_sd=("22.324", "17.005"), rate=("5.04", "0.98")),
    "repositioned_solar_cell":   dict(pos_rmse=("20.315", "4.240"), pos_sd=("17.988", "1.895"), rot_rmse=("41.652", "11.351"), rot_sd=("26.184", "7.886"), rate=("4.72", "0.42")),
}

# Tables 2 and 3: axis -> (rmse_cam, rmse_dt, sd_cam, sd_dt)
AXES = ["x", "y", "z", "roll_x", "yaw_y", "pitch_z"]
TABLE2_3 = {
    "fixed_pose_solar_cell": {
        "x": ("0.1932", "0.1857", "0.0443", "0.0187"), "y": ("0.4085", "0.0096", "0.3507", "0.0021"), "z": ("0.3235", "0.2531", "0.0946", "0.0160"),
        "roll_x": ("21.6611", "0.2016", "17.8126", "0.0039"), "yaw_y": ("7.0928", "3.8260", "7.0371", "0.0747"), "pitch_z": ("17.6827", "0.0231", "15.9722", "0.0003")},
    "fixed_pose_secondary_lens": {
        "x": ("0.5096", "0.3841", "0.3050", "0.1674"), "y": ("1.0987", "0.0301", "0.8395", "0.0085"), "z": ("0.4395", "0.2957", "0.3144", "0.1346"),
        "roll_x": ("14.0864", "0.0604", "12.8207", "0.0241"), "yaw_y": ("9.3953", "5.5393", "4.7986", "1.3584"), "pitch_z": ("21.3193", "0.2871", "19.3189", "0.0677")},
    "fixed_pose_primary_lens": {
        "x": ("2.3744", "0.6746", "1.7135", "0.6591"), "y": ("6.1715", "0.0329", "4.9203", "0.0328"), "z": ("2.7018", "1.4176", "1.5168", "0.5473"),
        "roll_x": ("30.8980", "0.6724", "28.2638", "0.5317"), "yaw_y": ("17.8876", "19.5177", "17.8704", "17.3202"), "pitch_z": ("20.2388", "0.5839", "20.1001", "0.5795")},
    "repositioned_solar_cell": {
        "x": ("4.258", "3.315", "4.039", "3.025"), "y": ("17.597", "0.638", "17.596", "0.635"), "z": ("9.216", "2.566", "9.178", "2.431"),
        "roll_x": ("27.052", "0.642", "21.830", "0.632"), "yaw_y": ("11.886", "11.266", "10.748", "10.350"), "pitch_z": ("27.096", "1.211", "20.043", "1.202")},
}

# Planar X-Z RMSE quoted in Section 4.1 (camera-only, DT-referenced)
PLANAR_XZ = {
    "fixed_pose_solar_cell": ("0.377", "0.314"),
    "fixed_pose_secondary_lens": ("0.673", "0.485"),
    "fixed_pose_primary_lens": ("3.597", "1.570"),
    "repositioned_solar_cell": ("10.152", "4.192"),
}

# Axis-wise percentage changes quoted in Section 4.1 (reduction; negative = increase)
TEXT_PERCENT = {
    "fixed_pose_solar_cell": {"rmse_x": "3.9", "rmse_z": "21.8", "rmse_yaw_y": "46.1", "planar_xz_rmse": "16.7"},
    "fixed_pose_secondary_lens": {"rmse_x": "24.6", "rmse_z": "32.7", "planar_xz_rmse": "28.0", "rmse_yaw_y": "41.0",
                                  "sd_x": "45.1", "sd_z": "57.2", "sd_yaw_y": "71.7"},
    "fixed_pose_primary_lens": {"rmse_x": "71.6", "rmse_z": "47.5", "planar_xz_rmse": "56.4",
                                "sd_yaw_y": "3.1", "rmse_yaw_y": "-9.1"},
    "repositioned_solar_cell": {"rmse_x": "22.1", "rmse_z": "72.2", "planar_xz_rmse": "58.7", "rmse_yaw_y": "5.2"},
}

CONDITIONS = {
    "fixed_pose_solar_cell": "01_fixed_pose/fixed_pose_solar_cell_{m}.csv",
    "fixed_pose_secondary_lens": "01_fixed_pose/fixed_pose_secondary_lens_{m}.csv",
    "fixed_pose_primary_lens": "01_fixed_pose/fixed_pose_primary_lens_{m}.csv",
    "repositioned_solar_cell": "02_repositioned_pose/repositioned_solar_cell_{m}.csv",
}
METHODS = ["camera_only", "dt_referenced"]

# --------------------------------------------------------------------------- metrics


def rmse(v: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.square(v))))


def sd(v: np.ndarray) -> float:
    return float(np.std(v, ddof=0))   # population SD, as in Eq. (11)


def unity_rotation(roll_x, yaw_y, pitch_z) -> Rotation:
    """Unity Quaternion.Euler(x, y, z) = Ry(y) * Rx(x) * Rz(z) (intrinsic Y-X-Z)."""
    return Rotation.from_euler("YXZ", np.column_stack([yaw_y, roll_x, pitch_z]), degrees=True)


def quaternion_error_deg(df: pd.DataFrame) -> np.ndarray:
    ref = unity_rotation(df.reference_roll_x_deg, df.reference_yaw_y_deg, df.reference_pitch_z_deg)
    est = unity_rotation(df.estimated_roll_x_deg, df.estimated_yaw_y_deg, df.estimated_pitch_z_deg)
    return np.degrees((ref.inv() * est).magnitude())


def pose_metrics(df: pd.DataFrame) -> dict:
    e = {a: df[f"error_{a}_mm" if a in ("x", "y", "z") else f"error_{a}_deg"].to_numpy() for a in AXES}
    pos = np.sqrt(e["x"] ** 2 + e["y"] ** 2 + e["z"] ** 2)
    # Combined rotation: use the quaternion error recorded at acquisition when the file has it
    # (as in the manuscript); otherwise recompute it from the exported Euler angles.
    recomputed = quaternion_error_deg(df)
    rot = df.quaternion_angular_error_deg.to_numpy() if "quaternion_angular_error_deg" in df else recomputed
    t_col = "elapsed_active_time_s" if "elapsed_active_time_s" in df else "elapsed_time_s"
    out = {f"rmse_{a}": rmse(v) for a, v in e.items()}
    out |= {f"sd_{a}": sd(v) for a, v in e.items()}
    out |= dict(
        n=len(df),
        pos_rmse=rmse(pos), pos_sd=sd(pos),
        rot_rmse=rmse(rot), rot_sd=sd(rot),
        planar_xz_rmse=rmse(np.sqrt(e["x"] ** 2 + e["z"] ** 2)),
        rate=len(df) / df[t_col].iloc[-1],
        rot_source="recorded" if "quaternion_angular_error_deg" in df else "euler",
        rot_rmse_from_euler=rmse(recomputed),
    )
    return out


def pct_reduction(before: float, after: float) -> float:
    return 100.0 * (before - after) / before

# --------------------------------------------------------------------------- comparison helpers


class Checker:
    def __init__(self):
        self.rows: list[tuple] = []

    def check(self, table: str, item: str, computed: float, printed, extra_tol: float = 0.0, note: str = ""):
        # Tolerance = half a unit in the last printed decimal place (+ float slack), plus any
        # extra tolerance, e.g. for rotation errors recomputed from rounded Euler angles.
        decimals = _decimals(printed)
        shown, printed = str(printed), float(printed)
        tol = 0.5 * 10 ** (-decimals) + 1e-9
        if abs(computed - printed) <= tol:
            status = "ok"
        elif abs(computed - printed) <= tol + extra_tol:
            status = f"ok ({note})"
        else:
            status = "MISMATCH"
        self.rows.append((table, item, shown, round(computed, decimals + 2), status))

    def report(self) -> int:
        df = pd.DataFrame(self.rows, columns=["table", "item", "manuscript", "recomputed", "status"])
        bad = df[df.status == "MISMATCH"]
        noted = df[(df.status != "ok") & (df.status != "MISMATCH")]
        print(f"\nChecked {len(df)} manuscript values: {len(df) - len(bad)} match, {len(bad)} differ.")
        if len(noted):
            print(f"{len(noted)} match only within the tolerance for rotations recomputed from Euler angles "
                  "(the file has no recorded quaternion error).")
        print()
        if len(bad):
            print(bad.to_string(index=False))
        return len(bad)


def _decimals(x) -> int:
    """Decimal places as printed in the manuscript (values are kept as strings so trailing zeros count)."""
    s = str(x)
    return len(s.split(".")[1]) if "." in s else 0

# --------------------------------------------------------------------------- main


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", type=Path, required=True,
                    help="Folder Digital_Twin_Precision_Assembly_Supplementary_Data")
    ap.add_argument("--out", type=Path, default=Path("results"),
                    help="Output folder for recomputed tables (default: ./results)")
    args = ap.parse_args()

    pose_dir = args.data / "01_pose_experiments"
    ins_dir = args.data / "02_insertion_experiments"
    args.out.mkdir(parents=True, exist_ok=True)
    chk = Checker()

    # ---------------- pose experiments
    metrics: dict[tuple[str, str], dict] = {}
    for cond, pattern in CONDITIONS.items():
        for m in METHODS:
            metrics[cond, m] = pose_metrics(pd.read_csv(pose_dir / pattern.format(m=m)))

    rows = []
    for (cond, m), r in metrics.items():
        rows.append({"condition": cond, "method": m, **r})
    summary = pd.DataFrame(rows)
    summary.to_csv(args.out / "pose_metrics_recomputed.csv", index=False, float_format="%.6f")

    for cond in CONDITIONS:
        c, d = metrics[cond, "camera_only"], metrics[cond, "dt_referenced"]
        for key, (pc, pd_) in TABLE1[cond].items():
            for r, printed, label in ((c, pc, "camera-only"), (d, pd_, "DT-ref")):
                euler = key.startswith("rot") and r["rot_source"] == "euler"
                chk.check("Table 1", f"{cond} {key} {label}", r[key], printed,
                          extra_tol=0.005 if euler else 0.0, note="Euler recompute")
        for ax, (rc, rd, sc, sdd) in TABLE2_3[cond].items():
            tab = "Table 3" if cond.startswith("repositioned") else "Table 2"
            chk.check(tab, f"{cond} RMSE {ax} camera-only", c[f"rmse_{ax}"], rc)
            chk.check(tab, f"{cond} RMSE {ax} DT-ref", d[f"rmse_{ax}"], rd)
            chk.check(tab, f"{cond} SD {ax} camera-only", c[f"sd_{ax}"], sc)
            chk.check(tab, f"{cond} SD {ax} DT-ref", d[f"sd_{ax}"], sdd)
        pc, pd_ = PLANAR_XZ[cond]
        chk.check("Sec. 4.1", f"{cond} planar X-Z RMSE camera-only", c["planar_xz_rmse"], pc)
        chk.check("Sec. 4.1", f"{cond} planar X-Z RMSE DT-ref", d["planar_xz_rmse"], pd_)

    # Percentages quoted in the abstract, Section 1 and Section 5
    fixed = [k for k in CONDITIONS if k.startswith("fixed")]
    pos_red = [pct_reduction(metrics[k, "camera_only"]["pos_rmse"], metrics[k, "dt_referenced"]["pos_rmse"]) for k in fixed]
    rot_red = [pct_reduction(metrics[k, "camera_only"]["rot_rmse"], metrics[k, "dt_referenced"]["rot_rmse"]) for k in fixed]
    rep_c, rep_d = metrics["repositioned_solar_cell", "camera_only"], metrics["repositioned_solar_cell", "dt_referenced"]
    chk.check("Abstract", "fixed-pose combined position RMSE reduction, min %", min(pos_red), "43.5")
    chk.check("Abstract", "fixed-pose combined position RMSE reduction, max %", max(pos_red), "78.0")
    chk.check("Sec. 5", "fixed-pose combined rotation RMSE reduction, min %", min(rot_red), "52.5")
    chk.check("Sec. 5", "fixed-pose combined rotation RMSE reduction, max %", max(rot_red), "87.2")
    chk.check("Sec. 1", "repositioned position RMSE reduction %", pct_reduction(rep_c["pos_rmse"], rep_d["pos_rmse"]), "79.1")
    chk.check("Sec. 1", "repositioned rotation RMSE reduction %", pct_reduction(rep_c["rot_rmse"], rep_d["rot_rmse"]), "72.7")
    chk.check("Sec. 5", "repositioned planar X-Z RMSE reduction %", pct_reduction(rep_c["planar_xz_rmse"], rep_d["planar_xz_rmse"]), "58.7")

    # Axis-wise percentages quoted in Section 4.1
    for cond, quoted in TEXT_PERCENT.items():
        c, d = metrics[cond, "camera_only"], metrics[cond, "dt_referenced"]
        for key, printed in quoted.items():
            chk.check("Sec. 4.1", f"{cond} {key} reduction %", pct_reduction(c[key], d[key]), printed)

    # ---------------- Section 4.1.1: DT-completed Y spread (fixed pose)
    sds = [1e3 * metrics[k, "dt_referenced"]["sd_y"] for k in fixed]  # mm -> um
    chk.check("Sec. 4.1.1", "DT-completed Y SD, smallest (um)", min(sds), "2")
    chk.check("Sec. 4.1.1", "DT-completed Y SD, largest (um)", max(sds), "33")
    for k in fixed:
        g = pd.read_csv(pose_dir / CONDITIONS[k].format(m="dt_referenced"))
        A = np.column_stack([g.estimated_x_m, g.estimated_z_m, np.ones(len(g))])
        co, *_ = np.linalg.lstsq(A, g.estimated_y_m, rcond=None)
        print(f"{k}: DT positions lie on a plane tilted {np.degrees(np.arctan(np.hypot(co[0], co[1]))):.2f} deg "
              "(support height measured along the inclined camera axis)")

    # ---------------- Section 4.1.2: the pose-1 transition reading and placement on the tilted platform
    rep = pd.read_csv(pose_dir / CONDITIONS["repositioned_solar_cell"].format(m="dt_referenced"))
    first = rep.iloc[0]
    chk.check("Sec. 4.1.2", "pose-1 first reading time (s)", first.elapsed_active_time_s, "0.17")
    chk.check("Sec. 4.1.2", "pose-1 first reading |Y error| (mm)", abs(first.error_y_mm), "11.0")
    chk.check("Sec. 4.1.2", "pose-1 first reading |pitch error| (deg)", abs(first.error_pitch_z_deg), "20.7")
    rest = rep.iloc[1:]
    chk.check("Sec. 4.1.2", "DT Y RMSE without it (mm)", rmse(rest.error_y_mm), "0.061")
    chk.check("Sec. 4.1.2", "DT roll RMSE without it (deg)", rmse(rest.error_roll_x_deg), "0.195")
    chk.check("Sec. 4.1.2", "DT pitch RMSE without it (deg)", rmse(rest.error_pitch_z_deg), "0.184")
    # Height of each placement relative to the real support surface beneath its camera-derived X-Z:
    # the reference pose's up-axis is the platform normal; remove the surface rise over the X-Z error.
    n = unity_rotation(rest.reference_roll_x_deg, rest.reference_yaw_y_deg, rest.reference_pitch_z_deg).apply([0, 1, 0])
    rise = (-n[:, 0] / n[:, 1]) * rest.error_x_mm + (-n[:, 2] / n[:, 1]) * rest.error_z_mm
    rel = rest.error_y_mm.to_numpy() - rise.to_numpy()
    chk.check("Sec. 4.1.2", "max offset from support surface (mm)", np.abs(rel).max(), "1.06")
    chk.check("Sec. 4.1.2", "RMS offset from support surface (mm)", rmse(rel), "0.37")

    # Per-pose X / Z RMSE (Fig. 9)
    per_pose = []
    for m in METHODS:
        df = pd.read_csv(pose_dir / CONDITIONS["repositioned_solar_cell"].format(m=m))
        for pid, g in df.groupby("pose_set_id"):
            per_pose.append({"method": m, "pose_set_id": pid, "n": len(g),
                             "rmse_x_mm": rmse(g.error_x_mm), "rmse_z_mm": rmse(g.error_z_mm)})
    pd.DataFrame(per_pose).to_csv(args.out / "repositioned_per_pose_rmse.csv", index=False, float_format="%.6f")

    # ---------------- insertion / collision monitoring (Table 4, Section 4.3)
    free = pd.read_csv(ins_dir / "01_contact_free/insertion_contact_free_trial_summary.csv")
    col = pd.concat([pd.read_csv(ins_dir / f"02_collision/insertion_collision_{i}_trial_summary.csv") for i in (1, 2)])
    table4 = {
        "collision executions detected, DT": (int(col.dt_collision_detected.sum()), 30),
        "collision executions detected, capacitance": (int(col.capacitance_collision_detected.sum()), 29),
        "contact-free without activation, DT": (int((free.dt_collision_detected == 0).sum()), 30),
        "contact-free without activation, capacitance": (int((free.capacitance_collision_detected == 0).sum()), 27),
    }
    for item, (computed, printed) in table4.items():
        chk.check("Table 4", item, computed, printed)
    chk.check("Sec. 3.5", "collision executions", len(col), 30)
    chk.check("Sec. 3.5", "contact-free executions", len(free), 30)

    # Lateral offsets of the collision trajectories (from reported start positions)
    x0 = free.actual_start_position_x_m.mean()
    for i, printed in ((1, "-0.518"), (2, "1.284")):
        t = col[col.collision_trajectory == f"collision_{i}"]
        chk.check("Sec. 3.5", f"Collision {i} lateral offset mm", 1e3 * (t.actual_start_position_x_m.mean() - x0), printed)

    # DT activation position along the path, per collision trajectory
    act = (col[col.dt_collision_detected == 1]
           .groupby("collision_trajectory").dt_path_position_mm.agg(["mean", lambda s: s.std(ddof=0), "count"]))
    act.columns = ["dt_activation_path_mean_mm", "dt_activation_path_sd_mm", "n"]
    act.to_csv(args.out / "dt_activation_positions.csv", float_format="%.6f")
    print("\nDT activation position along the insertion path:\n" + act.to_string(float_format=lambda v: f"{v:.4f}"))

    # ---------------- report
    n_bad = chk.report()
    pd.DataFrame(chk.rows, columns=["table", "item", "manuscript", "recomputed", "status"]).to_csv(
        args.out / "manuscript_check.csv", index=False)
    print(f"\nRecomputed tables written to {args.out.resolve()}")
    return 1 if n_bad else 0


if __name__ == "__main__":
    sys.exit(main())
