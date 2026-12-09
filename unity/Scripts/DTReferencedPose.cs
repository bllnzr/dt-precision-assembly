using System;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// DT-referenced pose validation and completion: the incoming (perception) pathway of the
/// DT mediation architecture (paper Sections 2.3–2.4, Eqs. 1–10).
///
/// Each update:
///  1. A camera-derived candidate pose x_c (Eq. 1) is read from the pose-estimation service
///     (MASt3R + solvePnP) and expressed in the DT world frame.
///  2. CameraOnly mode: the candidate is applied directly, as the baseline.
///  3. DTReferenced mode:
///     - Calibration (Eqs. 2–6): a rolling window of N support-normal offsets gives the
///       object-specific bias b_y,o and the frozen gate threshold tau_gate,o.
///     - Support reference: the DT is queried once per estimation event, at the camera-derived
///       X–Z (and yaw) of the first accepted candidate after the support configuration changes
///       (<see cref="DTSupportQuery"/>). y_s is the support height along the reference frame's
///       depth axis (a virtual depth reading); phi_s, theta_s come from the L-pattern normal.
///       The reference is held for later candidates and refreshed when the support moves.
///     - Validation (Eqs. 7–8): accept only if |(y_c + b_y,o) - y_s| &lt; tau_gate,o.
///     - Completion (Eq. 9): X, Z and yaw are kept from the camera; Y (seated height), roll and
///       pitch are taken from the held support reference.
///     - Rejected candidates leave the previously accepted pose unchanged (Eq. 10).
///
/// Scope: one-shot placement from a stationary support, not continuous tracking.
///
/// Camera poses come from <see cref="PoseServiceClient"/>; the support geometry is queried
/// through <see cref="DTSupportQuery"/> (raycasts).
/// </summary>
public class DTReferencedPose : MonoBehaviour
{
    public enum Mode { CameraOnly, DTReferenced }

    [Serializable]
    public class TrackedObject
    {
        public string name;
        [Tooltip("DT model of the component, placed under the reference frame of the support query.")]
        public GameObject model;
        [Tooltip("Distance (scene units) from the support surface to the model's reference point along the depth " +
                 "axis, so that the completed Y is the seated height (Eq. 9). 0 if the pivot is on the contact face.")]
        public float seatOffset;
        [Tooltip("Fixed camera-to-DT registration offset for this object (scene units).")]
        public Vector3 registrationOffset;
        [Tooltip("h_o: nominal height of the object reference above its support surface, in metres (used in Eq. 4).")]
        public float nominalHeightM = 0.001f;

        [Header("Calibration result (Eqs. 2–6), set at runtime")]
        public bool calibrated;
        [Tooltip("b_y,o (scene units)")] public float bias;
        [Tooltip("tau_gate,o (scene units)")] public float gate;
        [Tooltip("y^cal_s,o (scene units)")] public float supportYCal;

        [NonSerialized] public Transform defaultParent;
    }

    [Header("Objects")]
    public List<TrackedObject> objects = new List<TrackedObject>();
    [Tooltip("Index of the active object in 'objects'.")]
    public int obid;

    [Header("Connections")]
    public PoseServiceClient poseService;
    public DTSupportQuery support;
    public GameObject meca_gripper;
    public RollingPoseDifference6DOF logger;     // camera-only logger
    public RollingPoseDifference6DOF loggerDT;   // DT-referenced logger

    [Header("Method")]
    public Mode mode = Mode.DTReferenced;

    [Header("Camera pose conversion")]
    public float translationScale = 1f;
    public Vector3 cameraPositionOffset;
    public Vector3 cameraAngleOffset;

    [Header("Calibration parameters (Section 2.4)")]
    [Tooltip("Metres per scene unit. The thresholds below are given in metres, as in the paper.")]
    public float metresPerUnit = 1f;
    [Tooltip("N: rolling-window length")] public int windowSize = 10;
    [Tooltip("Multiplier on |r| in Eq. 4")] public float thresholdGain = 1.1f;
    [Tooltip("Lower clamp of tau_cal in Eq. 4 (m)")] public float thresholdFloorM = 5e-6f;
    [Tooltip("Margin added to h_o for the upper clamp in Eq. 4 (m)")] public float thresholdMarginM = 2e-3f;
    [Tooltip("Convergence threshold in Eq. 5 (m)")] public float convergenceM = 5e-4f;

    [Header("Support reference (held per estimation event)")]
    [Tooltip("Refresh the held support reference when the supporting collider moves more than this (mm).")]
    public float supportMoveToleranceMm = 0.05f;
    [Tooltip("Refresh the held support reference when the supporting collider rotates more than this (deg).")]
    public float supportMoveToleranceDeg = 0.05f;

    [Header("Loop")]
    public float updatePeriod = 0.1f;

    [Header("Runtime controls (toggle in the Inspector)")]
    [Tooltip("Acquire and place the active object. Cleared automatically when the camera returns no pose.")]
    public bool place;
    [Tooltip("Start (or restart) object-specific calibration for the active object.")]
    public bool startCalibration;
    public bool ingripper;
    public bool inworld;

    [Header("Diagnostics (read-only)")]
    public bool calibrating;
    public float lastResidual;          // r_y,k (Eq. 7) or r^cal_y,k (Eq. 3), scene units
    public float lastCalibrationTau;    // tau_cal,k (Eq. 4), scene units
    public int acceptedCount;
    public int rejectedCount;
    public bool supportReferenceHeld;

    readonly Queue<float> window = new Queue<float>();
    float windowSum;
    int calibratingObject = -1;
    bool haveCalibrationSupport;
    DTSupportQuery.SupportSample anchor;
    Vector3 anchorSurfacePos;
    Quaternion anchorSurfaceRot;

    void Start()
    {
        foreach (var o in objects)
        {
            o.defaultParent = o.model.transform.parent;
            o.model.SetActive(false);

            if (support != null && o.defaultParent != support.referenceFrame)
                Debug.LogWarning($"[{name}] '{o.name}' is placed under '{(o.defaultParent ? o.defaultParent.name : "scene root")}', " +
                                 $"but DTSupportQuery.referenceFrame is '{(support.referenceFrame ? support.referenceFrame.name : "scene root")}'. " +
                                 "Candidates and the support query must use the same frame.");
        }
        StartCoroutine(Loop());
    }

    IEnumerator Loop()
    {
        var wait = new WaitForSeconds(updatePeriod);
        while (true)
        {
            yield return wait;

            if (startCalibration)
            {
                startCalibration = false;
                BeginCalibration();
            }

            var o = objects[obid];
            if (place)
            {
                o.model.SetActive(true);
                o.model.transform.parent = o.defaultParent;
                ProcessFrame(o);
            }
            else
            {
                o.model.transform.parent = null;
            }

            if (ingripper)
            {
                ingripper = false;
                inworld = false;
                o.model.transform.parent = meca_gripper.transform;
            }
            if (inworld)
            {
                inworld = false;
                ingripper = false;
                o.model.transform.parent = null;
            }
        }
    }

    // ------------------------------------------------------------------ per-frame update

    void ProcessFrame(TrackedObject o)
    {
        // Acquisition stops when the camera service returns no pose (same behaviour as the original script).
        place = false;
        string rsp = poseService.getpose();
        if (string.IsNullOrEmpty(rsp) || rsp == "Read Error" || !rsp.Contains("translation")) return;
        place = true;

        if (!ParseJSON(rsp, out Vector3 translation, out Vector3 rotation)) return;
        translation = translation * translationScale + cameraPositionOffset;
        rotation += cameraAngleOffset;

        // Camera-derived candidate x_c in the DT world frame (Eq. 1).
        Vector3 pc = translation + o.registrationOffset;
        Vector3 rc = new Vector3(-rotation.x, -rotation.y, -rotation.z);   // (phi_c, psi_c, theta_c)

        if (mode == Mode.CameraOnly)
        {
            o.model.transform.localPosition = pc;
            o.model.transform.localEulerAngles = rc;
            if (logger) logger.OnPoseUpdated();
            return;
        }

        if (calibrating)
        {
            Calibrate(o, pc, rc.y);
            return;   // calibration samples are not reported (Section 3)
        }

        if (!o.calibrated)
        {
            Debug.LogWarning($"[{name}] '{o.name}' is not calibrated: set 'startCalibration' first.");
            return;
        }

        ValidateAndComplete(o, pc, rc.y);
    }

    // ------------------------------------------------------------------ calibration (Eqs. 2–6)

    void BeginCalibration()
    {
        if (mode != Mode.DTReferenced)
        {
            Debug.LogWarning($"[{name}] Calibration only applies in DTReferenced mode.");
            return;
        }
        var o = objects[obid];
        o.calibrated = false;
        ResetSupportReference();
        window.Clear();
        windowSum = 0f;
        haveCalibrationSupport = false;
        calibratingObject = obid;
        calibrating = true;
        Debug.Log($"[{name}] Calibrating '{o.name}'. Keep the object and its support stationary.");
    }

    void Calibrate(TrackedObject o, Vector3 pc, float yawC)
    {
        if (calibratingObject != obid)
        {
            calibrating = false;
            Debug.LogWarning($"[{name}] Active object changed during calibration: calibration aborted.");
            return;
        }

        // y^cal_s,o: queried from the DT once at the calibration configuration (support is stationary).
        if (!haveCalibrationSupport)
        {
            if (!support.TryQuery(pc.x, pc.z, yawC, out var s)) return;
            o.supportYCal = s.height;
            haveCalibrationSupport = true;
        }

        // Rolling window of camera-derived support-normal offsets.
        float offset = pc.y - o.supportYCal;
        window.Enqueue(offset);
        windowSum += offset;
        if (window.Count > windowSize) windowSum -= window.Dequeue();
        if (window.Count < windowSize) return;   // test only once the window is full (k >= N)

        float b = -windowSum / window.Count;                                          // Eq. 2
        float r = (pc.y + b) - o.supportYCal;                                         // Eq. 3
        float tau = Mathf.Clamp(thresholdGain * Mathf.Abs(r),
                                ToUnits(thresholdFloorM),
                                ToUnits(o.nominalHeightM + thresholdMarginM));        // Eq. 4
        lastResidual = r;
        lastCalibrationTau = tau;

        if (tau <= ToUnits(convergenceM))                                             // Eq. 5
        {
            o.bias = b;                                                               // Eq. 6
            o.gate = tau;
            o.calibrated = true;
            calibrating = false;
            acceptedCount = rejectedCount = 0;
            Debug.Log($"[{name}] '{o.name}' calibrated: bias = {b * metresPerUnit * 1e3f:F4} mm, " +
                      $"gate = {tau * metresPerUnit * 1e3f:F4} mm.");
        }
    }

    // ------------------------------------------------------------------ support reference

    /// <summary>
    /// Start a new estimation event: the next candidate that passes the gate sets the support
    /// reference again. Call before each one-shot estimate (e.g. each pickup); it is also
    /// called automatically when the supporting collider moves.
    /// </summary>
    public void ResetSupportReference()
    {
        supportReferenceHeld = false;
        anchor = default(DTSupportQuery.SupportSample);
    }

    bool SupportMoved()
    {
        if (!supportReferenceHeld || anchor.surface == null) return false;
        Transform t = anchor.surface.transform;
        float movedMm = Vector3.Distance(t.position, anchorSurfacePos) * metresPerUnit * 1e3f;
        float turnedDeg = Quaternion.Angle(t.rotation, anchorSurfaceRot);
        return movedMm > supportMoveToleranceMm || turnedDeg > supportMoveToleranceDeg;
    }

    // ------------------------------------------------------------------ validation + completion (Eqs. 7–10)

    void ValidateAndComplete(TrackedObject o, Vector3 pc, float yawC)
    {
        // The support moved since the reference was taken: refresh it before validating (Section 4.1.2).
        if (SupportMoved()) ResetSupportReference();

        DTSupportQuery.SupportSample s;
        bool tentative = !supportReferenceHeld;
        if (tentative)
        {
            // Query at this candidate's camera-derived X–Z and yaw; it becomes the held reference
            // only if this candidate passes the gate, so the reference comes from the first accepted one.
            if (!support.TryQuery(pc.x, pc.z, yawC, out s))
            {
                rejectedCount++;   // no support associated: keep the previous pose
                return;
            }
        }
        else
        {
            s = anchor;
        }

        float ry = (pc.y + o.bias) - s.height;   // Eq. 7
        lastResidual = ry;

        if (Mathf.Abs(ry) >= o.gate)              // Eq. 8 fails: keep the previous pose (Eq. 10)
        {
            rejectedCount++;
            return;
        }

        if (tentative)
        {
            anchor = s;
            anchorSurfacePos = s.surface.transform.position;
            anchorSurfaceRot = s.surface.transform.rotation;
            supportReferenceHeld = true;
        }

        // Eq. 9: X, Z and yaw from the camera; seated Y, roll and pitch from the support reference.
        Transform m = o.model.transform;
        m.localPosition = new Vector3(pc.x, s.height + o.seatOffset, pc.z);
        m.localRotation = Quaternion.Euler(s.roll, yawC, s.pitch);

        acceptedCount++;
        if (loggerDT) loggerDT.OnPoseUpdated();
    }

    // ------------------------------------------------------------------ helpers

    float ToUnits(float metres) => metres / metresPerUnit;

    [Serializable]
    class PoseMessage
    {
        public float[] translation;
        public float[] Rotation;
    }

    /// <summary>
    /// Parse the pose-service JSON: {"translation":[x,y,z], "Rotation":[rx,ry,rz]}.
    /// Camera axes are mapped to the DT frame as (x, z, y); the translation is divided by 10
    /// before the calibrated translationScale is applied.
    /// </summary>
    public static bool ParseJSON(string jsonString, out Vector3 translation, out Vector3 rotation)
    {
        translation = Vector3.zero;
        rotation = Vector3.zero;
        try
        {
            var msg = JsonUtility.FromJson<PoseMessage>(jsonString);
            if (msg?.translation == null || msg.Rotation == null || msg.translation.Length < 3 || msg.Rotation.Length < 3)
                throw new FormatException("missing 'translation' or 'Rotation'");

            translation = new Vector3(msg.translation[0], msg.translation[2], msg.translation[1]) / 10f;
            rotation = new Vector3(msg.Rotation[0], msg.Rotation[2], msg.Rotation[1]);
            return true;
        }
        catch (Exception e)
        {
            Debug.LogError("Error parsing pose JSON: " + e.Message + " " + jsonString);
            return false;
        }
    }
}
