# Digital-Twin-Empowered Precision Robotic Assembly

This repository contains the implementation and analysis scripts accompanying the paper:

> B. Nazeer, C. S. Pradeep, P. A. Vargas, M. S. Erden, X. Luo, X. Kong,
> **Digital-Twin-Empowered Precision Robotic Assembly**,
> *Robotics and Computer-Integrated Manufacturing* (under review).

The experimental data are published separately in the
[Heriot-Watt University research data repository](https://doi.org/10.17861/ca46bd07-6d81-4cd0-9281-34f7f9c04a0f).

## Overview

A synchronised geometric digital twin (DT) acts as a bidirectional
application-level mediator between robotic perception and control.

On the incoming pathway, the DT provides an independent geometric
reference for validating and completing camera-derived 6D object poses.
The underlying camera-based pose estimator remains unchanged.

At the camera-derived X–Z position of the object, a ray cast along
the camera depth axis provides the support height as a virtual depth
measurement. Two additional rays form a yaw-aligned L-shaped pattern
from which the support roll and pitch are calculated.

The **geometric gate** evaluates the consistency of each camera-derived
pose with the DT support height. For accepted candidates, the final
object pose combines camera-derived and DT-derived components.

| Pose component | Source |
|---|---|
| X position | Camera |
| Y position | DT support geometry |
| Z position | Camera |
| Roll | DT support geometry |
| Yaw | Camera |
| Pitch | DT support geometry |

The support reference is established at the first accepted candidate
and retained until the support configuration changes or the reference
is explicitly reset. The implementation targets one-shot pose estimation
and placement from a stationary support.

The deployed geometric gate validates the camera-derived height
coordinate. The complementary orientation check investigated in
Section 4.2 of the paper was evaluated offline. Support roll and pitch
used for pose completion are obtained directly from the DT geometry.

On the outgoing pathway, the same synchronised DT state supports
motion-command mediation, object-state propagation and geometric
monitoring during robotic execution.

<p align="center">
  <img src="media/S1_preview.gif" width="420"
       alt="Solar-cell pickup attempt 1. The camera-only pose is shown above and the DT-referenced pose below.">
  <br>
  <em>Supplementary Video S1, attempt 1 of 10. Top: camera-only pose.
  Bottom: DT-referenced pose.
  <a href="media/S1_pickup_demonstration.mp4">Full video (95 s)</a>.</em>
</p>

## Supplementary video

[`media/S1_pickup_demonstration.mp4`](media/S1_pickup_demonstration.mp4)
shows ten consecutive solar-cell pickup attempts per condition from
independently randomised cell positions, with no attempts omitted.

Each panel shows the physical assembly cell, the DT world-frame view,
the estimated object pose and the feature correspondences used for
pose estimation.

| Condition | Successful pickup attempts |
|---|---:|
| Camera-only | 1/10 |
| DT-referenced | 10/10 |

This video is an independent qualitative demonstration recorded
separately from the physical pickup experiment reported in Section 4.3
of the paper, which comprised 30 attempts per condition (5/30
camera-only and 29/30 DT-referenced).

The video attempts are excluded from the reported experimental results.

The repository copy is compressed. The full-quality version accompanies
the article.

## Repository layout

```text
analysis/
  reproduce_results.py          Pose metrics and insertion statistics

media/
  S1_pickup_demonstration.mp4    Supplementary Video S1 (compressed)
  S1_preview.gif                 Preview of the first pickup attempt

pose_service/
  pose_service.py                MASt3R correspondences and solvePnP
  tcp_server.py                  TCP request/response pose server
  frames.py                      Fallback image loader
  requirements.txt               Pose-service dependencies
  reference_images/              Component-specific reference images
                                 (supplied by the user)

unity/Scripts/
  DTSupportQuery.cs              DT support-geometry raycasting
  DTReferencedPose.cs            Calibration, gating and pose completion
  PoseServiceClient.cs           Non-blocking TCP pose client
  RollingPoseDifference6DOF.cs   Pose-error calculation and CSV export

requirements.txt                 Analysis dependencies
CITATION.cff                     Citation information
LICENSE                          MIT licence
```

## Correspondence between the paper and implementation

| Paper | Implementation |
|---|---|
| Section 2.3 — Camera-based pose estimation | [`pose_service.py`](pose_service/pose_service.py) |
| Section 2.4, Eq. (1) — Camera-derived pose transformation | `DTReferencedPose.ParseJSON`, `ProcessFrame` |
| Section 2.4, Eqs. (2)–(6) — Object-specific calibration | `DTReferencedPose.Calibrate` |
| Section 2.4, Eqs. (7)–(10) — Geometric validation and pose completion | `DTReferencedPose.ValidateAndComplete` |
| Section 2.4 — Support height, roll and pitch estimation | `DTSupportQuery.TryQuery` |
| Section 2.4 — Support-reference establishment and refresh | `DTReferencedPose.ResetSupportReference` |
| Section 2.5 — Support association and capture regions | [`DTSupportQuery.cs`](unity/Scripts/DTSupportQuery.cs) |
| Section 3.3 — Pose-error metrics | [`RollingPoseDifference6DOF.cs`](unity/Scripts/RollingPoseDifference6DOF.cs) |
| Section 4.1, Tables 1–3 — Pose accuracy and repeatability | [`reproduce_results.py`](analysis/reproduce_results.py) |
| Section 4.1, Fig. 9 — Per-configuration translation errors | [`reproduce_results.py`](analysis/reproduce_results.py) |
| Sections 3.6 and 4.4 — Insertion demonstration | [`reproduce_results.py`](analysis/reproduce_results.py) and the completed-run analysis below |

The repository provides the core perception, geometric validation,
pose completion and measurement implementations. Hardware-specific
robot controllers, proprietary equipment interfaces and the complete
Unity assembly scene are outside its scope.

## Experimental data

The experimental data are available from the Heriot-Watt University
research data repository.

**Dataset DOI:** [10.17861/ca46bd07-6d81-4cd0-9281-34f7f9c04a0f](https://doi.org/10.17861/ca46bd07-6d81-4cd0-9281-34f7f9c04a0f)

The supplementary data folder has the following structure.

```text
Digital_Twin_Precision_Assembly_Supplementary_Data/
  01_pose_experiments/
    01_fixed_pose/
    02_repositioned_pose/
    pose_summary.csv

  02_insertion_experiments/
    01_contact_free/
    02_collision/

  README.txt
  data_manifest.csv
```

The dataset includes:

- Per-reading pose measurements for the fixed-pose experiments.
- Per-reading pose measurements for the repositioned-pose experiments.
- Reference and estimated object poses.
- Translational and rotational pose errors.
- Insertion trial summaries and time-series measurements.
- DT geometric-overlap and capacitance activation records.

The dataset's `README.txt` describes the individual files, and
`data_manifest.csv` provides file information and SHA-256 checksums.

The dataset was archived before the final manuscript restructuring.
The paper-to-code mapping above follows the current manuscript
numbering.

### Experimental conditions

The fixed-pose experiments comprise three components:

- Solar cell.
- Secondary lens.
- Primary lens.

For each component, 100 measurements were recorded per method at a
fixed practical reference pose.

The repositioned-pose experiment comprises ten solar-cell configurations
generated using a six-degree-of-freedom hexapod, with 30 measurements
per configuration and method.

Camera-only and DT-referenced measurements were acquired in separate
runs at the same nominal configurations. Both conditions used the same
upstream camera-based pose estimator.

The DT-referenced datasets contain accepted pose updates only.
Rejected candidates retained the previously accepted object pose and
did not generate additional measurement rows.

## Reproducing the results

### 1. Installation

The analysis requires Python 3.9 or later, NumPy, pandas and SciPy.

Clone the repository and install the analysis dependencies.

```bash
git clone https://github.com/bllnzr/dt-precision-assembly.git
cd dt-precision-assembly

python -m pip install -r requirements.txt
```

Download and extract the supplementary dataset separately.

The physical robotic assembly system, Unity, MASt3R and camera
hardware are unnecessary for the numerical analysis.

### 2. Pose metrics and insertion statistics

Run the following commands from the repository root, replacing the
dataset path with its local location.

```bash
DATA_DIR="/path/to/Digital_Twin_Precision_Assembly_Supplementary_Data"

python analysis/reproduce_results.py --data "$DATA_DIR"
```

An alternative output directory can be specified using `--out`.

```bash
python analysis/reproduce_results.py \
    --data "$DATA_DIR" \
    --out results
```

The script recomputes the pose-error metrics reported in Tables 1–3,
the corresponding percentage changes in Section 4.1, and descriptive
statistics from the insertion trajectories.

The following files are generated.

| Output file | Contents |
|---|---|
| `pose_metrics_recomputed.csv` | Per-axis and combined RMSE, SD and output rate for each condition and method |
| `repositioned_per_pose_rmse.csv` | X and Z RMSE for each hexapod configuration (Fig. 9) |
| `dt_activation_positions.csv` | Mean DT activation positions and standard deviations along the offset insertion trajectories |
| `manuscript_check.csv` | Comparison of recomputed values with the reference values embedded in the script |

The default output directory is `results/`.

### 3. Metric definitions

Metric definitions follow Section 3.3 of the paper.

- Translational errors are expressed in millimetres.
- Rotational errors are expressed in degrees.
- Root mean square error (RMSE) is calculated relative to the
  corresponding practical reference pose.
- Standard deviation (SD) uses the population definition (1/N).
- Combined positional error is calculated from the per-reading
  Euclidean distance between estimated and reference positions.
- Combined rotational error is calculated from the angular difference
  between estimated and reference orientations.
- Output rate is calculated using the recorded measurement count
  and active acquisition time.

Where a recorded quaternion angular error is unavailable, the analysis
reconstructs the orientation difference from the exported Unity Euler
angles.

The orientation convention is roll about X, yaw about Y and pitch
about Z.

### 4. Completed-run insertion analysis

The insertion demonstration in Sections 3.6 and 4.4 illustrates the
downstream use of the DT-referenced object state during robotic
assembly.

The supplementary dataset retains all 30 nominal insertion attempts.
Four attempts were interrupted by the independent force-threshold
stopping mechanism before completing the programmed trajectory.

The following trial IDs are excluded from the completed-run analysis.

```text
20260703_190226_0018
20260703_190226_0019
20260703_190226_0020
20260703_190226_0021
```
These stops were caused by a transient force-sensor malfunction.

The resulting analysis comprises 26 completed nominal executions and
30 deliberately offset executions.

The original analysis script retains the all-attempt insertion
summaries and their associated reference checks. Its insertion-related
table and section labels correspond to an earlier manuscript version.

To reproduce the completed-run activation counts reported in
Section 4.4 directly from the archived CSV files, run the following
command in Bash using the `DATA_DIR` variable defined above.

```bash
python - "$DATA_DIR" <<'PY'
from pathlib import Path
import sys
import pandas as pd

root = Path(sys.argv[1]) / "02_insertion_experiments"

nominal = pd.read_csv(
    root / "01_contact_free/insertion_contact_free_trial_summary.csv"
)

offset = pd.concat(
    [
        pd.read_csv(
            root / f"02_collision/insertion_collision_{i}_trial_summary.csv"
        )
        for i in (1, 2)
    ],
    ignore_index=True,
)

interrupted = {
    f"20260703_190226_{i:04d}" for i in range(18, 22)
}

assert interrupted <= set(nominal["trial_id"])

completed = nominal.loc[
    ~nominal["trial_id"].isin(interrupted)
]

for label, trials in [("Nominal", completed), ("Offset", offset)]:
    n = len(trials)
    dt = trials["dt_collision_detected"].sum()
    cap = trials["capacitance_collision_detected"].sum()

    print(f"{label} | DT {dt}/{n} | Capacitance {cap}/{n}")
PY
```

Expected output:

```text
Nominal | DT 0/26 | Capacitance 2/26
Offset | DT 30/30 | Capacitance 29/30
```

These counts describe activation events under the experimental
conditions and respective sensor thresholds. Quantitative evaluation
of collision-detection accuracy and stopping performance is outside
the scope of the demonstration.

The analysis reads the original CSV files without modifying the
archived dataset.

### 5. Scope of reproduction

The supplied analysis script covers the live pose-measurement
experiments and insertion trajectory statistics.

The additional offline geometric-gating analysis in Section 4.2,
including Fig. 10 and Table 4, evaluates the gate using recorded
camera-only candidates. It includes matched random rejection,
alternative geometric references, calibration sensitivity and a
complementary orientation constraint.

The offline replay implementation is not included in the current
analysis script.

The complementary orientation constraint described by Eq. (12) was
evaluated exclusively offline. The deployed geometric gate and the
physical pickup experiments used the support-height constraint.

The physical pickup outcomes in Section 4.3 were recorded separately
and are reported descriptively in the paper. They are not calculated
from the pose-measurement CSV files.

## Running the system

The experimental assembly cell comprised the following principal
hardware.

| Equipment | Function |
|---|---|
| Meca500 | Assembly robot |
| Dobot E3 | Camera-carrying robot |
| PI H-811.I2 | Six-degree-of-freedom positioning hexapod |
| RGB camera | Image acquisition for object pose estimation |

The implementation is divided into a Python-based camera pose service
and a Unity-based geometric DT.

### 1. Camera pose service (Python)

The camera pose estimator combines MASt3R feature correspondences
with Perspective-n-Point (solvePnP) pose estimation.

The same estimator is used in the camera-only and DT-referenced
conditions. Geometric validation and pose completion are performed
subsequently in Unity.

#### Dependencies

Clone MASt3R with its DUSt3R dependency and install the required
Python packages.

```bash
git clone --recursive https://github.com/naver/mast3r ~/mast3r

python -m pip install \
    -r ~/mast3r/requirements.txt \
    -r ~/mast3r/dust3r/requirements.txt

python -m pip install -r pose_service/requirements.txt
```

Download the following checkpoint using the instructions in the
[MASt3R repository](https://github.com/naver/mast3r#checkpoints).

```text
MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth
```

The example below assumes that the checkpoint is stored in
`~/mast3r/checkpoints/`.

#### Reference images

Place a reference image of the component in
[`pose_service/reference_images/`](pose_service/reference_images/).

For example:

```text
pose_service/reference_images/solar_cell.jpeg
```

Component-specific reference images must be supplied by the user.

The pose estimator constructs a planar template from the matched
reference-image pixels. Translation estimates are therefore expressed
in template units and converted into scene units in Unity using a
calibrated scale.

#### Starting the pose service

```bash
python pose_service/pose_service.py \
    --mast3r-dir ~/mast3r \
    --checkpoint ~/mast3r/checkpoints/MASt3R_ViTLarge_BaseDecoder_512_catmlpdpt_metric.pth \
    --reference pose_service/reference_images/solar_cell.jpeg \
    --camera-index 0
```

Replace `solar_cell.jpeg` with the reference image of the component
being estimated.

The default TCP port is `5000`.

The service responds to a `get pose` request with a JSON message
using the following structure.

```json
{
  "translation": [0.0, 0.0, 0.0],
  "Rotation": [0.0, 0.0, 0.0]
}
```

The translation array contains `[tx, ty, tz]`, and the rotation array
contains `[roll, pitch, yaw]`.

The Unity client receives the pose and maps it into the DT coordinate
frame.

#### Camera intrinsics and centre cropping

The experimental pose estimator uses a 256 × 256 px centre crop of
the original 640 × 480 RGB frame.

Before solving PnP, the principal point of the calibrated camera
intrinsic matrix is adjusted by subtracting the horizontal and vertical
crop offsets. The focal lengths and distortion coefficients remain
unchanged.

This preserves consistency between the image coordinates of the
feature correspondences and the camera model used for pose estimation.

Crop-adjusted intrinsics are enabled by default (`--crop-intrinsics`),
consistent with the experimental implementation reported in the paper.

The optional `--uncorrected-intrinsics` flag is provided for legacy
compatibility and was not used in the reported experiments.

When using a different camera or acquisition resolution, replace the
camera intrinsic matrix `K` and distortion coefficients `DIST` in
[`pose_service.py`](pose_service/pose_service.py) with the corresponding
calibrated values. Ensure that the acquisition resolution matches the
calibration.

#### Additional service options

| Argument | Description |
|---|---|
| `--camera-index` | OpenCV camera device index |
| `--host` | TCP server bind address |
| `--port` | TCP server port (default `5000`) |
| `--contrast` | Initial image contrast gain |
| `--brightness` | Initial image brightness offset |
| `--no-display` | Run without OpenCV display windows |
| `--crop-intrinsics` | Enable crop-adjusted camera intrinsics (default) |
| `--uncorrected-intrinsics` | Use the original full-frame intrinsic matrix |

MASt3R, DUSt3R and their associated model checkpoints are distributed
separately under their respective licences.

### 2. Geometric digital twin (Unity)

The DT implementation was developed and tested using
**Unity 2022.3.17f1**.

Add the scripts in [`unity/Scripts/`](unity/Scripts/) to a Unity
project with TextMeshPro installed.

The experimental Unity scene uses metres as the unit of length.

#### Step 1 — Configure the support geometry

Create a dedicated Unity layer named `Support`.

Assign the relevant support colliders to this layer, including:

- Component positioning jigs.
- Hexapod platform.
- Gripper-jaw capture regions.
- Other surfaces used for geometric pose validation.

Exclude the colliders of the objects being estimated from the support
layer to prevent self-intersection during raycasting.

Small support surfaces can be represented using enlarged capture
regions. The experimental gripper-jaw implementation used a
30 × 30 mm capture region, as described in Section 2.5.

Trigger colliders are supported.

#### Step 2 — Configure the support query

Add `DTSupportQuery` to the scene and configure the following fields.

| Parameter | Description |
|---|---|
| `referenceFrame` | Coordinate frame in which candidate object poses are expressed |
| `supportMask` | Layer mask containing the support geometry |
| `rayOriginHeight` | Ray origin height above the support surfaces |
| `raySpacing` | Distance between the central ray and each offset ray |
| `maxDistance` | Maximum raycast distance |
| `requireSameSurface` | Require all three rays to intersect the same support collider |

In the experiments, `referenceFrame` was the camera-attached frame
under which the object models were placed. Its Y axis corresponded
to the camera depth direction.

Three parallel rays are cast along the negative Y direction of this
frame. The central ray establishes the support height, while the two
offset rays determine the local support gradients used to calculate
roll and pitch.

#### Step 3 — Configure the pose-service connection

Add `PoseServiceClient` to the scene.

Set the IP address and TCP port of the Python pose service.

For a local connection, the default settings are:

```text
IP address: 127.0.0.1
Port:       5000
```

The client requests pose estimates in a background task and makes
the latest received estimate available to the Unity application
without blocking the main thread.

#### Step 4 — Configure DT-referenced pose estimation

Add `DTReferencedPose` and link the pose-service client and
support-query components.

Add one entry to the `objects` list for each assembly component.

| Parameter | Description |
|---|---|
| `model` | DT model of the component |
| `registrationOffset` | Component-specific registration offset |
| `nominalHeightM` | Nominal reference height above the support surface |
| `seatOffset` | Distance from the support surface to the model's reference point |

Place each component model under the same `referenceFrame` used by
`DTSupportQuery`.

Set `seatOffset` to zero when the model pivot lies on the contact
face.

Configure the camera-to-DT registration using the following fields.

- `translationScale`
- `cameraPositionOffset`
- `cameraAngleOffset`
- `metresPerUnit`

These parameters depend on the camera calibration, reference-image
scale and physical-to-virtual registration of the assembly system.

#### Step 5 — Configure pose-error logging

Add two instances of `RollingPoseDifference6DOF` for the camera-only
and DT-referenced conditions.

For each logger, assign:

- `measuredObject` — the estimated object transform.
- `actualObject` — the practical reference transform.
- `exportFileName` — the output CSV filename.
- `readingsPerPose` — the required number of readings per configuration.

Link the camera-only logger to `logger` and the DT-referenced logger
to `loggerDT` in `DTReferencedPose`.

The logger supports translational and rotational RMSE, population SD,
combined positional error, quaternion angular error and CSV export.

#### Step 6 — Select the estimation mode

Two operating modes are available.

| Mode | Behaviour |
|---|---|
| `CameraOnly` | Applies the registered camera-derived pose directly |
| `DTReferenced` | Applies geometric validation and DT-based pose completion |

Select the active component using `obid`.

In `CameraOnly` mode, enable `place` to begin pose acquisition.

In `DTReferenced` mode:

1. Position the component at a stationary calibration configuration.
2. Enable `place` and trigger `startCalibration`.
3. Keep the component and support stationary until calibration converges.
4. Confirm that the component's `calibrated` field is enabled.
5. Begin DT-referenced pose estimation.

Object-specific calibration establishes the support-height bias and
geometric validation threshold described in Eqs. (2)–(6) of the paper.

Calibration samples are excluded from the subsequent pose-error
measurements.

### 3. Support-reference management

The support reference is established using the first candidate that
passes the geometric gate.

Subsequent candidates are evaluated against this held reference until
the supporting collider moves beyond the configured translation or
rotation tolerance, or the reference is explicitly reset.

The relevant configuration fields are:

- `supportMoveToleranceMm`
- `supportMoveToleranceDeg`

Before a new independent one-shot estimation event, such as a new
pickup attempt, call:

```csharp
ResetSupportReference();
```

The next accepted candidate establishes a new support reference.

The held-reference implementation assumes that the object remains
stationary relative to its support during an estimation event.
Continuous tracking would require support evaluation at each update.

## Experimental scope and limitations

The method relies on accurate registration between the physical
assembly cell and its geometric DT, appropriate representation of
the support surfaces, and a valid association between the estimated
object and its support.

Geometric gating can reject unreliable estimates but also reduces
the frequency of accepted updates. Its effectiveness depends on
the relationship between errors in the camera-derived pose components
and the geometric constraint being evaluated.

For a stationary support, known fixture geometry can provide an
equivalent geometric reference. A synchronised DT enables the
reference to follow changes in the assembly configuration.

The supplied implementation demonstrates the method using an
RGB-based MASt3R–solvePnP pose-estimation pipeline. Integration with
other estimators requires the corresponding pose transformation,
registration and calibration.

## Citation

If you use this implementation in your research, please cite the
associated paper.

> B. Nazeer, C. S. Pradeep, P. A. Vargas, M. S. Erden, X. Luo, X. Kong,
> **Digital-Twin-Empowered Precision Robotic Assembly**,
> *Robotics and Computer-Integrated Manufacturing* (under review).

Machine-readable citation information is available in
[`CITATION.cff`](CITATION.cff).

If you use the experimental data, please also cite the supplementary
dataset.

**Dataset DOI:** [10.17861/ca46bd07-6d81-4cd0-9281-34f7f9c04a0f](https://doi.org/10.17861/ca46bd07-6d81-4cd0-9281-34f7f9c04a0f)

## Licence

The code and media in this repository are released under the
[MIT Licence](LICENSE).

The experimental data are released separately under the licence
specified in the Heriot-Watt University research data repository.

Third-party software, including MASt3R, DUSt3R and their associated
model checkpoints, remains subject to its respective licence.
These third-party implementations and checkpoints are not
redistributed in this repository.

## Acknowledgements

This research was supported by the Engineering and Physical Sciences
Research Council (EPSRC) under grant **EP/T024844/1**.

The concentrator-photovoltaic assembly samples were provided by
Chitendai Ltd.
