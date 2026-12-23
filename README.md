# Digital-Twin-Empowered Precision Robotic Assembly

Code for the paper (the data are published separately, see [Data](#data)):

> B. Nazeer, C. S. Pradeep, P. A. Vargas, M. S. Erden, X. Luo, X. Kong,
> **Digital-Twin-Empowered Precision Robotic Assembly**, *Robotics and Computer-Integrated Manufacturing* (under review).

A synchronised geometric digital twin (DT) mediates between robotic perception and control.
On the incoming path, the DT raycasts its synchronised support geometry at the camera-derived
X–Z position of the object: a ray along the camera depth axis gives the support height (a
virtual depth reading), and an L-shaped set of rays gives the support roll and pitch. Each
camera-derived 6D pose must agree with that support height (the **geometric gate**); accepted
poses keep X, Z and yaw from the camera and take Y, roll and pitch from the DT. The support
reference is taken at the first accepted candidate and held until the support moves, so the
method targets one-shot placement rather than continuous tracking. On the outgoing path, the
same DT state is used for motion-command mediation and collision monitoring.

<p align="center">
  <img src="media/S1_preview.gif" width="420"
       alt="Solar-cell pickup attempt 1: camera-only pose (top) fails, DT-referenced pose (bottom) succeeds">
  <br>
  <em>Supplementary Video S1, attempt 1 of 10. Top: camera-only pose. Bottom: DT-referenced pose.
  <a href="media/S1_pickup_demonstration.mp4">Full video (95 s)</a>.</em>
</p>

## Supplementary video

[`media/S1_pickup_demonstration.mp4`](media/S1_pickup_demonstration.mp4) shows ten consecutive
solar-cell pickup attempts per condition from independently randomised cell positions, with no
attempts omitted: 1/10 successful with camera-only poses and 10/10 with DT-referenced poses.
Each panel shows the physical cell, the DT world-frame view, the estimated object pose and the
feature matching used for pose estimation. This is a qualitative demonstration recorded
separately from the 30-trial pickup experiment reported in the paper (5/30 vs 29/30).
The repository copy is compressed; the full-quality version accompanies the article.

## Repository layout

```
analysis/
  reproduce_results.py      Recomputes Tables 1–4 and the percentages in the text from the data
media/
  S1_pickup_demonstration.mp4   Supplementary Video S1 (compressed)
  S1_preview.gif            Attempt 1 of S1, shown above
pose_service/
  pose_service.py           Camera pose estimator: MASt3R correspondences + solvePnP (Section 2.3)
  tcp_server.py             "get pose" request/response server for the Unity client
  frames.py                 Fallback image loader for in-memory frames
  reference_images/         One reference image per component (add your own)
unity/Scripts/
  DTSupportQuery.cs         L-shaped raycast query of the DT support geometry (Section 2.4)
  DTReferencedPose.cs       Calibration, geometric gate and pose completion (Eqs. 1–10)
  PoseServiceClient.cs      Non-blocking TCP client for the pose service
  RollingPoseDifference6DOF.cs  Pose-error logger: RMSE, SD, quaternion error, CSV export (Section 3.3)
```

| Paper | Code |
|---|---|
| Section 2.3, camera-based pose estimation | `pose_service/pose_service.py` |
| Section 2.4, Eqs. 2–6, object-specific calibration | `DTReferencedPose.Calibrate` |
| Section 2.4, Eqs. 7–10, geometric gate and completion | `DTReferencedPose.ValidateAndComplete` |
| Section 2.4, support height along the camera depth axis; roll and pitch from the yaw-aligned L-pattern | `DTSupportQuery.TryQuery` |
| Section 2.4, support reference taken at the first accepted candidate and held until the support moves | `DTReferencedPose.ValidateAndComplete`, `ResetSupportReference` |
| Section 3.3, pose-error metrics | `RollingPoseDifference6DOF.cs`, `analysis/reproduce_results.py` |
| Tables 1–4, Section 4 | `analysis/reproduce_results.py` |

## Data

The experimental data are not stored in this repository. They are available from the
Heriot-Watt University research data repository at
[https://doi.org/10.17861/ca46bd07-6d81-4cd0-9281-34f7f9c04a0f](https://doi.org/10.17861/ca46bd07-6d81-4cd0-9281-34f7f9c04a0f)
as `Digital_Twin_Precision_Assembly_Supplementary_Data`:
per-reading pose files for the fixed-pose and repositioned-pose experiments, and per-trial
summaries and time series for the insertion and collision-monitoring experiments.
The folder's `README.txt` describes each file, and `data_manifest.csv` lists SHA-256 checksums.

## Reproducing the results

Requires Python 3.9+. Download the data folder, then:

```bash
pip install -r requirements.txt
python analysis/reproduce_results.py --data path/to/Digital_Twin_Precision_Assembly_Supplementary_Data
```

The script recomputes every pose metric and insertion outcome from the raw CSVs, checks each
of the 189 values it covers against the value printed in the paper (Tables 1–4 and the figures
quoted in Sections 4.1–4.3), and writes the recomputed tables to `results/`:

- `pose_metrics_recomputed.csv`: per-axis and combined RMSE / SD and output rate for each condition and method
- `repositioned_per_pose_rmse.csv`: per-pose X and Z RMSE (Fig. 9)
- `dt_activation_positions.csv`: DT activation position along the insertion path (Section 4.3)
- `manuscript_check.csv`: every value checked against the paper

Metric definitions follow Section 3.3: population SD (1/N), combined position error from the
per-reading Euclidean error, and combined rotation error from the per-reading quaternion angle.
Orientations are Unity Euler angles (roll about X, yaw about Y, pitch about Z).

## Running the system

The physical cell (Meca500 assembly robot, Dobot E3 camera robot, PI H-811.I2 hexapod) is not
needed to read or reuse the method. The two parts below are what run in the experiments.

### 1. Pose service (Python)

```bash
git clone --recursive https://github.com/naver/mast3r ~/mast3r
pip install -r ~/mast3r/requirements.txt -r ~/mast3r/dust3r/requirements.txt
pip install -r pose_service/requirements.txt
# download MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth as described in the MASt3R README

python pose_service/pose_service.py \
    --mast3r-dir ~/mast3r \
    --checkpoint ~/mast3r/checkpoints/MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth \
    --reference pose_service/reference_images/<component>.jpeg \
    --camera-index 0
```

The service answers each `get pose` request with
`{"translation": [tx, ty, tz], "Rotation": [roll, pitch, yaw]}`. The estimator uses a planar
template built from the reference-image pixels, so the translation is in template units; Unity
converts it to scene units with a calibrated scale. MASt3R is distributed under its own
non-commercial licence and is not included here.

**Camera intrinsics and centre cropping.** The pose estimator uses a
256 × 256 px centre crop of the original 640 × 480 RGB frame. Before
solving PnP, the principal point of the calibrated camera intrinsic
matrix is adjusted by subtracting the horizontal and vertical crop
offsets. The focal lengths and distortion coefficients remain unchanged.
This preserves consistency between the image coordinates of the feature
correspondences and the camera model used for pose estimation.

Crop-adjusted intrinsics are enabled by default (`--crop-intrinsics`),
consistent with the experimental implementation reported in the paper.
The optional `--uncorrected-intrinsics` flag is provided for legacy
compatibility and was not used in the reported experiments.

### 2. DT (Unity)

Add the scripts in `unity/Scripts` to a Unity project (tested with Unity `<VERSION>`; TextMeshPro
is required by the logger). Scene units are metres.

1. Put every support surface (jigs, hexapod platform, gripper-jaw capture regions) on a dedicated
   *Support* layer. Small supports such as the gripper jaw use an enlarged capture region
   (30 × 30 mm in the paper, Section 2.5). This can be a trigger collider.
2. Add `DTSupportQuery`. Set `referenceFrame` to the frame in which candidate poses are placed
   (the parent of the object models; in the experiments this was camera-attached, so its Y axis
   is the camera depth direction). Set `supportMask` to the Support layer and `rayOriginHeight`
   above every support surface.
3. Add `PoseServiceClient` and set the pose service address.
4. Add `DTReferencedPose`. Link the client and the support query, and add one entry per component:
   its DT model (placed under `referenceFrame`), its registration offset, its nominal reference
   height `h_o`, and its `seatOffset` from the support surface to the model's reference point
   (0 if the pivot is on the contact face).
5. Add two `RollingPoseDifference6DOF` loggers (camera-only and DT-referenced), each with the
   estimated model as `measuredObject` and the reference pose as `actualObject`.
6. In Play mode, set `place` to start acquisition. In DT-referenced mode, set `startCalibration`
   once per object at a calibration pose, then evaluate. The support reference is refreshed
   automatically when the supporting collider moves; call `ResetSupportReference()` before each
   new one-shot estimate (for example, before each pickup).

## Citation

If you use this code or data, please cite the paper (see `CITATION.cff`). If you use the data,
please also cite the dataset (DOI [10.17861/ca46bd07-6d81-4cd0-9281-34f7f9c04a0f](https://doi.org/10.17861/ca46bd07-6d81-4cd0-9281-34f7f9c04a0f)).

## Licence

Code and media: MIT (see `LICENSE`). The data are released separately under the licence given in their repository.

## Acknowledgements

Supported by the Engineering and Physical Sciences Research Council (EPSRC) [EP/T024844/1].
The concentrator-photovoltaic assembly samples were provided by Chitendai Ltd.
