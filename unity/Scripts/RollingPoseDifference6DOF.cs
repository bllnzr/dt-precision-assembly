using System.Collections.Generic;
using System.Text;
using System.IO;
using UnityEngine;
using TMPro;

#if UNITY_EDITOR
using UnityEditor;
#endif

public class RollingPoseDifference6DOF : MonoBehaviour
{
    [Header("Objects")]
    public Transform measuredObject;
    public Transform actualObject;

    [Header("Rolling / Total Readings")]
    public int snapshotCount = 600; // total readings kept across all poses

    [Header("Auto Pause Between Pose Sets")]
    public bool autoPauseEnabled = true;
    public int readingsPerPose = 30;

    [Header("Display")]
    public TMP_Text tmpText;

    [Header("Export")]
    public string exportFileName = "PoseMetricsAcrossPoses.csv";

    private bool isPaused = false;
    private int totalReadingNo = 0;
    private int readingsSinceResume = 0;
    private int poseSetNo = 1;

    private float activeElapsedTime = 0f;
    private float lastResumeTime = 0f;

    [Header("Duplicate-Reading Filter")]
    [Tooltip("A reading is stored only if the measured position has changed by at least this much (mm) on at least " +
             "one axis since the last stored reading. The pose client returns its cached pose until a new one arrives, " +
             "so this removes repeated logging of the same pose.")]
    public float movementThresholdMM = 0.0001f;

    private int skippedUnchanged = 0;

    private Vector3 lastRecordedPosition;
    private bool hasLastRecordedPosition = false;

    private struct Reading
    {
        public int readingNo;
        public int poseSetNo;
        public float elapsedTime;

        public Vector3 actualPos;
        public Vector3 measuredPos;

        public Vector3 actualRotEuler;
        public Vector3 measuredRotEuler;

        public Vector3 posError;
        public Vector3 rotErrorEuler;

        public float euclideanError;
        public float quatAngleError;
    }

    private struct Metrics
    {
        public Vector3 transAcc;
        public Vector3 rotAcc;

        public Vector3 transPrec;
        public Vector3 rotPrec;

        public float combinedPosAcc;
        public float combinedRotAcc;

        public float combinedPosPrec;
        public float combinedRotPrec;
    }

    private readonly Queue<Reading> readings = new Queue<Reading>();

    private void Start()
    {
        ResetReadings();
    }

    public void OnPoseUpdated()
    {
        if (isPaused)
        {
            DisplayMetrics();
            return;
        }

        if (measuredObject == null || actualObject == null)
        {
            Display("Assign measuredObject and actualObject.");
            return;
        }

        AddReading();
        DisplayMetrics();

        if (autoPauseEnabled && readingsSinceResume >= readingsPerPose)
        {
            PauseReadings();
            DisplayMetrics();
        }
    }

    private void AddReading()
    {
        if (!IsValidTransform(actualObject) || !IsValidTransform(measuredObject))
        {
            Debug.LogWarning("Skipped invalid transform reading.");
            return;
        }

        // Only add a reading if at least ONE position axis
        // has changed by movementThresholdMM since the last accepted reading.
        Vector3 currentPosition = measuredObject.position;

        if (hasLastRecordedPosition)
        {
            Vector3 change = currentPosition - lastRecordedPosition;
            float threshold = movementThresholdMM / 1000f;   // scene units are metres

            bool movedEnough =
                Mathf.Abs(change.x) >= threshold ||
                Mathf.Abs(change.y) >= threshold ||
                Mathf.Abs(change.z) >= threshold;

            if (!movedEnough)
            {
                skippedUnchanged++;
                return;
            }
        }

        Vector3 actualEuler = NormalizeEuler(actualObject.rotation.eulerAngles);
        Vector3 measuredEuler = NormalizeEuler(measuredObject.rotation.eulerAngles);

        Vector3 posError = measuredObject.position - actualObject.position;

        Vector3 rotErrorEuler = new Vector3(
            Mathf.DeltaAngle(actualEuler.x, measuredEuler.x),
            Mathf.DeltaAngle(actualEuler.y, measuredEuler.y),
            Mathf.DeltaAngle(actualEuler.z, measuredEuler.z)
        );

        float euclideanError = posError.magnitude;
        float quatAngleError = AngleBetween(actualObject.rotation, measuredObject.rotation);

        if (!IsFinite(posError) ||
            !IsFinite(rotErrorEuler) ||
            !IsFinite(euclideanError) ||
            !IsFinite(quatAngleError))
        {
            Debug.LogWarning("Skipped invalid pose error reading.");
            return;
        }

        totalReadingNo++;
        readingsSinceResume++;

        Reading r = new Reading
        {
            readingNo = totalReadingNo,
            poseSetNo = poseSetNo,
            elapsedTime = GetActiveElapsedTime(),

            actualPos = actualObject.position,
            measuredPos = measuredObject.position,

            actualRotEuler = actualEuler,
            measuredRotEuler = measuredEuler,

            posError = posError,
            rotErrorEuler = rotErrorEuler,

            euclideanError = euclideanError,
            quatAngleError = quatAngleError
        };

        readings.Enqueue(r);

        // Update ONLY after the reading was successfully accepted.
        lastRecordedPosition = currentPosition;
        hasLastRecordedPosition = true;

        while (readings.Count > snapshotCount)
            readings.Dequeue();
    }

    public void PauseReadings()
    {
        if (isPaused)
            return;

        activeElapsedTime += Time.time - lastResumeTime;
        isPaused = true;

        DisplayMetrics();
    }

    public void ResumeReadings()
    {
        if (!isPaused)
            return;

        poseSetNo++;
        readingsSinceResume = 0;
        lastResumeTime = Time.time;
        isPaused = false;

        DisplayMetrics();
    }

    public void TogglePause()
    {
        if (isPaused)
            ResumeReadings();
        else
            PauseReadings();
    }

    public void ResetReadings()
    {
        readings.Clear();

        isPaused = false;
        totalReadingNo = 0;
        readingsSinceResume = 0;
        poseSetNo = 1;
        skippedUnchanged = 0;
        hasLastRecordedPosition = false;

        activeElapsedTime = 0f;
        lastResumeTime = Time.time;

        Display("Readings reset.");
    }

    private float GetActiveElapsedTime()
    {
        if (isPaused)
            return activeElapsedTime;

        return activeElapsedTime + (Time.time - lastResumeTime);
    }

    private Metrics CalculateMetrics()
    {
        List<float> px = new List<float>();
        List<float> py = new List<float>();
        List<float> pz = new List<float>();

        // Paper convention (Section 2.1): roll about X, yaw about Y (support normal), pitch about Z.
        List<float> rollX = new List<float>();
        List<float> yawY = new List<float>();
        List<float> pitchZ = new List<float>();

        List<float> posCombined = new List<float>();
        List<float> rotCombined = new List<float>();

        foreach (Reading r in readings)
        {
            px.Add(r.posError.x);
            py.Add(r.posError.y);
            pz.Add(r.posError.z);

            rollX.Add(r.rotErrorEuler.x);
            yawY.Add(r.rotErrorEuler.y);
            pitchZ.Add(r.rotErrorEuler.z);

            posCombined.Add(r.euclideanError);
            rotCombined.Add(r.quatAngleError);
        }

        return new Metrics
        {
            transAcc = new Vector3(RMSE(px), RMSE(py), RMSE(pz)),
            rotAcc = new Vector3(RMSE(rollX), RMSE(yawY), RMSE(pitchZ)),

            transPrec = new Vector3(StdDev(px), StdDev(py), StdDev(pz)),
            rotPrec = new Vector3(StdDev(rollX), StdDev(yawY), StdDev(pitchZ)),

            combinedPosAcc = RMSE(posCombined),
            combinedRotAcc = RMSE(rotCombined),

            combinedPosPrec = StdDev(posCombined),
            combinedRotPrec = StdDev(rotCombined)
        };
    }

    private void DisplayMetrics()
    {
        if (readings.Count == 0)
        {
            Display(
                $"Readings Stored: 0/{snapshotCount}\n" +
                $"Pose Set: {poseSetNo}\n" +
                $"Paused: {isPaused}\n" +
                $"Readings This Pose: {readingsSinceResume}/{readingsPerPose}\n" +
                $"Elapsed Active Time: {GetActiveElapsedTime():F3} s"
            );
            return;
        }

        Metrics m = CalculateMetrics();

        StringBuilder sb = new StringBuilder();

        sb.AppendLine($"Readings Stored: {readings.Count}/{snapshotCount}");
        sb.AppendLine($"Total Readings: {totalReadingNo}");
        sb.AppendLine($"Skipped (unchanged pose): {skippedUnchanged}");
        sb.AppendLine($"Current Pose Set: {poseSetNo}");
        sb.AppendLine($"Paused: {isPaused}");
        sb.AppendLine($"Readings This Pose: {readingsSinceResume}/{readingsPerPose}");
        sb.AppendLine($"Elapsed Active Time: {GetActiveElapsedTime():F3} s");
        sb.AppendLine();

        sb.AppendLine("TRANSLATIONAL ACCURACY RMSE ACROSS ALL POSES");
        sb.AppendLine($"X: {m.transAcc.x * 1000f:F3} mm | Y: {m.transAcc.y * 1000f:F3} mm | Z: {m.transAcc.z * 1000f:F3} mm");

        sb.AppendLine("ROTATIONAL ACCURACY RMSE ACROSS ALL POSES");
        sb.AppendLine($"Roll/X: {m.rotAcc.x:F3}° | Yaw/Y: {m.rotAcc.y:F3}° | Pitch/Z: {m.rotAcc.z:F3}°");

        sb.AppendLine();

        sb.AppendLine("TRANSLATIONAL PRECISION SD ACROSS ALL POSES");
        sb.AppendLine($"X: {m.transPrec.x * 1000f:F3} mm | Y: {m.transPrec.y * 1000f:F3} mm | Z: {m.transPrec.z * 1000f:F3} mm");

        sb.AppendLine("ROTATIONAL PRECISION SD ACROSS ALL POSES");
        sb.AppendLine($"Roll/X: {m.rotPrec.x:F3}° | Yaw/Y: {m.rotPrec.y:F3}° | Pitch/Z: {m.rotPrec.z:F3}°");

        sb.AppendLine();

        sb.AppendLine("COMBINED ACROSS ALL POSES");
        sb.AppendLine($"Combined Positional Accuracy: {m.combinedPosAcc * 1000f:F3} mm");
        sb.AppendLine($"Combined Rotational Accuracy: {m.combinedRotAcc:F3}°");
        sb.AppendLine($"Combined Positional Precision: {m.combinedPosPrec * 1000f:F3} mm");
        sb.AppendLine($"Combined Rotational Precision: {m.combinedRotPrec:F3}°");

        Display(sb.ToString());
    }

    public void ExportCSV()
    {
        if (readings.Count == 0)
        {
            Debug.LogWarning("No readings to export.");
            return;
        }

        Metrics m = CalculateMetrics();

        string filePath = Path.Combine(Application.dataPath, exportFileName);
        StringBuilder csv = new StringBuilder();

        csv.AppendLine(
            "Reading No," +
            "Pose Set No," +
            "Actual Position X,Actual Position Y,Actual Position Z," +
            "Actual Rotation Roll X,Actual Rotation Yaw Y,Actual Rotation Pitch Z," +
            "Measured Position X,Measured Position Y,Measured Position Z," +
            "Measured Rotation Roll X,Measured Rotation Yaw Y,Measured Rotation Pitch Z," +
            "Error X mm,Error Y mm,Error Z mm," +
            "Euclidean Error mm," +
            "Error Roll X deg,Error Yaw Y deg,Error Pitch Z deg," +
            "Quaternion Error deg," +
            "Translational Accuracy RMSE X mm,Translational Accuracy RMSE Y mm,Translational Accuracy RMSE Z mm," +
            "Rotational Accuracy RMSE Roll X deg,Rotational Accuracy RMSE Yaw Y deg,Rotational Accuracy RMSE Pitch Z deg," +
            "Translational Precision SD X mm,Translational Precision SD Y mm,Translational Precision SD Z mm," +
            "Rotational Precision SD Roll X deg,Rotational Precision SD Yaw Y deg,Rotational Precision SD Pitch Z deg," +
            "Combined Positional Accuracy mm," +
            "Combined Rotational Accuracy deg," +
            "Combined Positional Precision mm," +
            "Combined Rotational Precision deg," +
            "Elapsed Active Time Seconds"
        );

        foreach (Reading r in readings)
        {
            csv.AppendLine(
                $"{r.readingNo}," +
                $"{r.poseSetNo}," +

                // Positions in metres with 9 decimals (1 nm), so that micrometre-level errors are not
                // limited by the export resolution.
                $"{r.actualPos.x:F9},{r.actualPos.y:F9},{r.actualPos.z:F9}," +
                $"{r.actualRotEuler.x:F6},{r.actualRotEuler.y:F6},{r.actualRotEuler.z:F6}," +

                $"{r.measuredPos.x:F9},{r.measuredPos.y:F9},{r.measuredPos.z:F9}," +
                $"{r.measuredRotEuler.x:F6},{r.measuredRotEuler.y:F6},{r.measuredRotEuler.z:F6}," +

                $"{r.posError.x * 1000f:F6},{r.posError.y * 1000f:F6},{r.posError.z * 1000f:F6}," +
                $"{r.euclideanError * 1000f:F6}," +

                $"{r.rotErrorEuler.x:F6},{r.rotErrorEuler.y:F6},{r.rotErrorEuler.z:F6}," +
                $"{r.quatAngleError:F6}," +

                $"{m.transAcc.x * 1000f:F6},{m.transAcc.y * 1000f:F6},{m.transAcc.z * 1000f:F6}," +
                $"{m.rotAcc.x:F6},{m.rotAcc.y:F6},{m.rotAcc.z:F6}," +

                $"{m.transPrec.x * 1000f:F6},{m.transPrec.y * 1000f:F6},{m.transPrec.z * 1000f:F6}," +
                $"{m.rotPrec.x:F6},{m.rotPrec.y:F6},{m.rotPrec.z:F6}," +

                $"{m.combinedPosAcc * 1000f:F6}," +
                $"{m.combinedRotAcc:F6}," +
                $"{m.combinedPosPrec * 1000f:F6}," +
                $"{m.combinedRotPrec:F6}," +

                $"{r.elapsedTime:F6}"
            );
        }

        File.WriteAllText(filePath, csv.ToString());
        Debug.Log($"Pose metrics exported to: {filePath} " +
                  $"({readings.Count} readings; {skippedUnchanged} skipped as unchanged, threshold {movementThresholdMM} mm).");

#if UNITY_EDITOR
        AssetDatabase.Refresh();
#endif
    }

    private float RMSE(List<float> values)
    {
        if (values.Count == 0)
            return 0f;

        float sumSq = 0f;

        foreach (float v in values)
        {
            if (!IsFinite(v))
                continue;

            sumSq += v * v;
        }

        return Mathf.Sqrt(sumSq / values.Count);
    }

    private float StdDev(List<float> values)
    {
        if (values.Count <= 1)
            return 0f;

        float mean = 0f;
        int validCount = 0;

        foreach (float v in values)
        {
            if (!IsFinite(v))
                continue;

            mean += v;
            validCount++;
        }

        if (validCount <= 1)
            return 0f;

        mean /= validCount;

        float sumSq = 0f;

        foreach (float v in values)
        {
            if (!IsFinite(v))
                continue;

            float d = v - mean;
            sumSq += d * d;
        }

        return Mathf.Sqrt(sumSq / validCount);
    }

    private Vector3 NormalizeEuler(Vector3 e)
    {
        return new Vector3(
            NormalizeAngle(e.x),
            NormalizeAngle(e.y),
            NormalizeAngle(e.z)
        );
    }

    private float NormalizeAngle(float angle)
    {
        angle %= 360f;

        if (angle > 180f)
            angle -= 360f;

        if (angle < -180f)
            angle += 360f;

        return angle;
    }

    /// <summary>
    /// Rotation angle (deg) between two orientations, computed in double precision.
    /// Unity's Quaternion.Angle returns 0 for any angle below about 0.16 degrees
    /// (it treats |dot| &gt; 1 - 1e-6 as equal), which truncates small errors.
    /// </summary>
    private static float AngleBetween(Quaternion a, Quaternion b)
    {
        Quaternion d = Quaternion.Inverse(a) * b;
        double v = System.Math.Sqrt((double)d.x * d.x + (double)d.y * d.y + (double)d.z * d.z);
        double w = System.Math.Abs((double)d.w);
        return (float)(2.0 * System.Math.Atan2(v, w) * (180.0 / System.Math.PI));
    }

    private bool IsFinite(float v)
    {
        return !float.IsNaN(v) && !float.IsInfinity(v);
    }

    private bool IsFinite(Vector3 v)
    {
        return IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);
    }

    private bool IsFinite(Quaternion q)
    {
        return IsFinite(q.x) && IsFinite(q.y) && IsFinite(q.z) && IsFinite(q.w);
    }

    private bool IsValidTransform(Transform t)
    {
        return t != null &&
               IsFinite(t.position) &&
               IsFinite(t.localPosition) &&
               IsFinite(t.localScale) &&
               IsFinite(t.rotation) &&
               IsFinite(t.localRotation);
    }

    private void Display(string msg)
    {
        if (tmpText != null)
            tmpText.text = msg;
    }
}

#if UNITY_EDITOR
[CustomEditor(typeof(RollingPoseDifference6DOF))]
public class RollingPoseDifference6DOFEditor : Editor
{
    public override void OnInspectorGUI()
    {
        DrawDefaultInspector();

        RollingPoseDifference6DOF script = (RollingPoseDifference6DOF)target;

        GUILayout.Space(10);

        if (GUILayout.Button("Pause / Resume Readings"))
            script.TogglePause();

        if (GUILayout.Button("Export CSV"))
            script.ExportCSV();

        if (GUILayout.Button("Reset Full Experiment"))
            script.ResetReadings();
    }
}
#endif