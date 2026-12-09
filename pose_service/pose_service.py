#!/usr/bin/env python3
"""
Camera-based pose estimation service (paper Section 2.3).

For every live camera frame:
  1. Centre-crop the frame to 256 x 256 px and convert it to greyscale. Adjust the camera
     principal point for the crop before PnP (the default, as in the experiments).
  2. Find dense feature correspondences between the live crop and the component's
     reference image with MASt3R (reciprocal nearest neighbours of the descriptors).
  3. Build a planar template model from the matched reference-image pixels: each point is
     (u - u_mean, v - v_mean, 0) in reference-image pixel units.
  4. Solve Perspective-n-Point (cv2.solvePnPRansac, SOLVEPNP_ITERATIVE) for the template
     pose relative to the camera.
  5. Send the pose to the Unity DT when it asks for one ("get pose"):
         {"translation": [tx, ty, tz], "Rotation": [roll, pitch, yaw]}
     The translation is in template (reference-image pixel) units. Unity converts it to
     scene units with a calibrated scale and maps the axes into the DT world frame
     (DTReferencedPose.ParseJSON).

This is the unmodified estimator used for both the camera-only and the DT-referenced
results; DT-referenced validation and completion happen in Unity.

Requirements: MASt3R (https://github.com/naver/mast3r, which includes DUSt3R) and its
checkpoint MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth. MASt3R is released under
its own non-commercial licence and is not redistributed here.

Example:
    python pose_service.py --mast3r-dir ~/mast3r \
        --checkpoint ~/mast3r/checkpoints/MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth \
        --reference reference_images/solar_cell.jpeg --camera-index 0
"""
from __future__ import annotations

import argparse
import json
import logging
import sys
from pathlib import Path

import cv2
import numpy as np

from tcp_server import PoseServer

log = logging.getLogger("pose_service")

# Intrinsics of the RGB camera used in the experiments (640 x 480 stream).
K = np.array([[487.21819263, 0.0, 330.4454691],
              [0.0, 487.03833392, 240.42800387],
              [0.0, 0.0, 1.0]], dtype=float)
DIST = np.array([0.09826893, -0.12269034, -0.00025819, 0.00056078, -0.23017616], dtype=float)

CROP = 256          # centre-crop size of the live frame (px)
MATCH_SIZE = 256    # image size passed to MASt3R
MIN_MATCHES = 7     # solvePnP needs more than 6 correspondences here


# --------------------------------------------------------------------------- MASt3R setup

def load_mast3r(mast3r_dir: Path, checkpoint: Path, device: str):
    """Import MASt3R/DUSt3R from a local clone and load the model."""
    for p in (mast3r_dir, mast3r_dir / "dust3r"):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
    from mast3r.model import AsymmetricMASt3R
    model = AsymmetricMASt3R.from_pretrained(str(checkpoint)).to(device).eval()
    return model


def get_load_frames():
    """
    Return a function that turns in-memory greyscale images into DUSt3R input views.
    Uses dust3r.utils.image.load_frames when the local DUSt3R copy provides it
    (the version used in the experiments), otherwise frames.load_frames.
    """
    try:
        from dust3r.utils.image import load_frames  # type: ignore
        return load_frames
    except ImportError:
        from frames import load_frames
        log.warning("dust3r.utils.image.load_frames not found; using frames.load_frames instead.")
        return load_frames


# --------------------------------------------------------------------------- frame sources

class OpenCVCamera:
    def __init__(self, index: int):
        self.cap = cv2.VideoCapture(index)
        if not self.cap.isOpened():
            raise RuntimeError(f"Camera {index} could not be opened")

    def read(self):
        ok, frame = self.cap.read()
        return frame if ok else None


class StreamedCamera:
    """Frames received over TCP from a separate camera process (as in the experimental setup)."""

    def __init__(self, host: str, port: int):
        from TCP_Communication3 import TCP_Client  # lab frame-streaming module
        self.client = TCP_Client(host, port)
        self.client.start()

    def read(self):
        frame = self.client.received
        return frame if isinstance(frame, np.ndarray) else None


# --------------------------------------------------------------------------- geometry helpers

def centre_crop(frame: np.ndarray, size: int = CROP):
    """Return the centre crop and its top-left offset (x1, y1) in the full frame."""
    h, w = frame.shape[:2]
    x1 = max(0, w // 2 - size // 2)
    y1 = max(0, h // 2 - size // 2)
    return frame[y1:min(h, y1 + size), x1:min(w, x1 + size)], (x1, y1)


def intrinsics_for_crop(offset) -> np.ndarray:
    """K for crop pixel coordinates: the principal point shifted by the crop offset.
    The distortion coefficients are unchanged (they are defined about the principal point)."""
    Kc = K.copy()
    Kc[0, 2] -= offset[0]
    Kc[1, 2] -= offset[1]
    return Kc


def rvec_to_euler_deg(rvec) -> np.ndarray:
    """Rotation vector -> (roll, pitch, yaw) in degrees, ZYX convention."""
    R, _ = cv2.Rodrigues(rvec)
    sy = np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    if sy >= 1e-6:
        x = np.arctan2(R[2, 1], R[2, 2])
        y = np.arctan2(-R[2, 0], sy)
        z = np.arctan2(R[1, 0], R[0, 0])
    else:
        x = np.arctan2(-R[1, 2], R[1, 1])
        y = np.arctan2(-R[2, 0], sy)
        z = 0.0
    return np.degrees([x, y, z])


def match(model, device, ref_view, live_view):
    """MASt3R reciprocal nearest-neighbour matches: returns (ref_pts, live_pts) in MATCH_SIZE pixels."""
    from dust3r.inference import inference
    from mast3r.fast_nn import fast_reciprocal_NNs
    out = inference([(ref_view, live_view)], model, device, batch_size=1, verbose=False)
    d1 = out["pred1"]["desc"].squeeze(0).detach()
    d2 = out["pred2"]["desc"].squeeze(0).detach()
    m0, m1 = fast_reciprocal_NNs(d1, d2, device=device, dist="dot", block_size=2 ** 13)
    return m0, m1, out


def estimate_pose(m0: np.ndarray, m1: np.ndarray, crop_shape, K_used: np.ndarray):
    """Planar-template PnP: reference-image pixels (centred, Z = 0) -> live-crop pixels."""
    h, w = crop_shape[:2]
    pts2d = m1[:, :2].astype(np.float32)
    pts2d[:, 0] *= w / float(MATCH_SIZE)
    pts2d[:, 1] *= h / float(MATCH_SIZE)

    centre = np.mean(m0[:, :2], axis=0)
    pts3d = np.zeros((m0.shape[0], 3), dtype=np.float32)
    pts3d[:, :2] = m0[:, :2] - centre

    # K_used is crop-adjusted by default (see main()).
    ok, rvec, tvec, _ = cv2.solvePnPRansac(pts3d, pts2d, K_used, DIST, flags=cv2.SOLVEPNP_ITERATIVE)
    return ok, rvec, tvec


# --------------------------------------------------------------------------- visualisation

def draw_pose(frame, rvec, tvec, K_used):
    W, H, D = 100, 10, 20   # cuboid in template (pixel) units
    box = np.float32([[-W / 2, -H / 2, 0], [W / 2, -H / 2, 0], [W / 2, H / 2, 0], [-W / 2, H / 2, 0],
                      [-W / 2, -H / 2, -D], [W / 2, -H / 2, -D], [W / 2, H / 2, -D], [-W / 2, H / 2, -D]])
    pts, _ = cv2.projectPoints(box, rvec, tvec, K_used, DIST)
    pts = pts.reshape(-1, 2).astype(int)
    for i in range(4):
        cv2.line(frame, tuple(pts[i]), tuple(pts[(i + 1) % 4]), (0, 255, 0), 2)
        cv2.line(frame, tuple(pts[i + 4]), tuple(pts[4 + (i + 1) % 4]), (0, 255, 0), 2)
        cv2.line(frame, tuple(pts[i]), tuple(pts[i + 4]), (0, 255, 0), 2)
    axes = np.float32([[0, 0, 0], [80, 0, 0], [0, 80, 0], [0, 0, -80]])
    a, _ = cv2.projectPoints(axes, rvec, tvec, K_used, DIST)
    a = a.reshape(-1, 2).astype(int)
    for j, col in ((1, (0, 0, 255)), (2, (0, 255, 0)), (3, (255, 0, 0))):
        cv2.line(frame, tuple(a[0]), tuple(a[j]), col, 3)
    return frame


def match_canvas(out, m0, m1, n=20):
    import torch
    mean = torch.tensor([0.5, 0.5, 0.5]).reshape(1, 3, 1, 1)
    std = torch.tensor([0.5, 0.5, 0.5]).reshape(1, 3, 1, 1)

    def to_bgr(v):
        img = (v["img"].cpu() * std + mean).squeeze(0)
        return cv2.cvtColor((img.permute(1, 2, 0).numpy() * 255).astype(np.uint8), cv2.COLOR_RGB2BGR)

    im0, im1 = to_bgr(out["view1"]), to_bgr(out["view2"])
    h1, w1 = im0.shape[:2]
    h2, w2 = im1.shape[:2]
    canvas = np.zeros((max(h1, h2), w1 + w2, 3), np.uint8)
    canvas[:h1, :w1], canvas[:h2, w1:] = im0, im1
    for i in np.linspace(0, m0.shape[0] - 1, min(n, m0.shape[0])).astype(int):
        p0 = (int(m0[i, 0]), int(m0[i, 1]))
        p1 = (int(m1[i, 0]) + w1, int(m1[i, 1]))
        col = tuple(int(c) for c in np.random.randint(0, 255, 3))
        cv2.line(canvas, p0, p1, col, 1)
        cv2.circle(canvas, p0, 3, col, -1)
        cv2.circle(canvas, p1, 3, col, -1)
    return canvas


# --------------------------------------------------------------------------- main loop

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mast3r-dir", type=Path, required=True, help="Local clone of naver/mast3r")
    ap.add_argument("--checkpoint", type=Path, required=True, help="MASt3R checkpoint (.pth)")
    ap.add_argument("--reference", type=Path, required=True, help="Reference image of the component")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--camera-index", type=int, help="Read frames directly from an OpenCV camera")
    src.add_argument("--frame-stream", metavar="HOST:PORT", help="Read frames from the lab TCP frame stream")
    ap.add_argument("--host", default="0.0.0.0", help="Pose server address (default 0.0.0.0)")
    ap.add_argument("--port", type=int, default=5000, help="Pose server port (default 5000)")
    ap.add_argument("--contrast", type=float, default=1.0, help="Initial contrast gain alpha (keys w/s)")
    ap.add_argument("--brightness", type=float, default=0.0, help="Initial brightness offset beta (keys a/d)")
    ap.add_argument("--no-display", action="store_true", help="Run without OpenCV windows")
    intrinsics_args = ap.add_mutually_exclusive_group()
    intrinsics_args.add_argument("--crop-intrinsics", dest="crop_intrinsics", action="store_true",
                                 help="Adjust the principal point to crop coordinates (default; used in experiments).")
    intrinsics_args.add_argument("--uncorrected-intrinsics", dest="crop_intrinsics", action="store_false",
                                 help="Use full-frame intrinsics with crop coordinates (legacy; not recommended).")
    ap.set_defaults(crop_intrinsics=True)
    args = ap.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    import torch
    device = "cuda" if torch.cuda.is_available() else "cpu"
    model = load_mast3r(args.mast3r_dir, args.checkpoint, device)
    load_frames = get_load_frames()

    ref = cv2.imread(str(args.reference))
    if ref is None:
        log.error("Reference image not found: %s", args.reference)
        return 1
    ref_view = load_frames([cv2.cvtColor(ref, cv2.COLOR_BGR2GRAY)], size=MATCH_SIZE)[0]
    if isinstance(ref_view["img"], list):
        ref_view["img"] = ref_view["img"][0]
    ref_view["img"] = ref_view["img"].to(device)

    if args.camera_index is not None:
        camera = OpenCVCamera(args.camera_index)
    else:
        host, port = args.frame_stream.rsplit(":", 1)
        camera = StreamedCamera(host, int(port))

    server = PoseServer(args.host, args.port)
    server.start()
    alpha, beta = args.contrast, args.brightness
    log.info("Model and reference ready on %s. Waiting for frames...", device)

    while True:
        frame = camera.read()
        if frame is None:
            if not args.no_display and (cv2.waitKey(1) & 0xFF) == 27:
                break
            continue

        frame, offset = centre_crop(cv2.convertScaleAbs(frame, alpha=alpha, beta=beta))
        # PnP image points use crop-local pixel coordinates. Shift the principal point
        # by the crop offset, as in the experiments (default).
        K_used = intrinsics_for_crop(offset) if args.crop_intrinsics else K
        live_view = load_frames([cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)], size=MATCH_SIZE)[0]

        try:
            m0, m1, out = match(model, device, ref_view, live_view)
        except Exception as e:  # noqa: BLE001
            log.error("Inference error: %s", e)
            break

        pose_frame = frame.copy()
        if m0.shape[0] >= MIN_MATCHES:
            ok, rvec, tvec = estimate_pose(m0, m1, frame.shape, K_used)
            if ok:
                roll, pitch, yaw = rvec_to_euler_deg(rvec)
                tx, ty, tz = tvec.flatten()
                server.send_pose(json.dumps({
                    "translation": [float(tx), float(ty), float(tz)],
                    "Rotation": [float(roll), float(pitch), float(yaw)],
                }).encode())

                if not args.no_display:
                    draw_pose(pose_frame, rvec, tvec, K_used)
                    for i, (label, v) in enumerate((("Tx", tx), ("Ty", ty), ("Tz", tz))):
                        cv2.putText(pose_frame, f"{label}: {v:.2f}", (20, 30 + 30 * i),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                    for i, (label, v) in enumerate((("Roll", roll), ("Pitch", pitch), ("Yaw", yaw))):
                        cv2.putText(pose_frame, f"{label}: {v:.1f}", (20, 130 + 30 * i),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        if args.no_display:
            continue
        cv2.imshow("MASt3R matches", match_canvas(out, m0, m1))
        cv2.imshow("6D pose", pose_frame)
        key = cv2.waitKey(1) & 0xFF
        if key == 27:                      # Esc
            break
        elif key == ord("w"):
            alpha += 0.1
        elif key == ord("s"):
            alpha = max(0.1, alpha - 0.1)
        elif key == ord("d"):
            beta += 5
        elif key == ord("a"):
            beta -= 5
        elif key == ord("r"):
            alpha, beta = 1.0, 0.0

    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
