using UnityEngine;

/// <summary>
/// DT support query (paper Section 2.4).
///
/// At a camera-derived planar position (x, z) the DT casts three parallel rays along the
/// depth axis (-Y) of <see cref="referenceFrame"/>, from origins that form an L-shaped
/// pattern aligned with the candidate's yaw:
///
///            (x, z) + d·v
///                 |
///      (x, z) --- (x, z) + d·u          u = Ry(yaw)·X,  v = Ry(yaw)·Z
///
/// The central ray identifies the support collider (support association; a small support
/// such as the gripper jaw can use an enlarged capture collider, Section 2.5) and gives the
/// support height y_s as the Y coordinate of the hit in the reference frame, i.e. measured
/// along the depth axis: a virtual depth reading of the support. The two offset hits give the
/// surface gradients along the yaw-aligned axes, from which the support roll phi_s (about X)
/// and pitch theta_s (about Z) follow, expressed relative to the object yaw so that
/// Quaternion.Euler(phi_s, yaw, theta_s) seats the object on the surface.
///
/// In the experiments the reference frame was the camera-attached frame in which candidate
/// poses are expressed (the parent of the object models); its Y axis is the camera depth
/// direction, inclined by about 1.4–3° to the DT vertical.
/// </summary>
public class DTSupportQuery : MonoBehaviour
{
    public struct SupportSample
    {
        /// <summary>y_s: Y of the central hit in the reference frame (along the depth axis).</summary>
        public float height;
        /// <summary>phi_s: support roll about X relative to the object yaw, degrees.</summary>
        public float roll;
        /// <summary>theta_s: support pitch about Z relative to the object yaw, degrees.</summary>
        public float pitch;
        /// <summary>Unit support normal in the reference frame.</summary>
        public Vector3 normal;
        /// <summary>The support collider hit by the central ray.</summary>
        public Collider surface;
    }

    [Tooltip("Frame the query is expressed in. Its Y axis is the depth direction along which rays are cast. " +
             "Use the frame in which candidate poses are placed (the parent of the object models); in the " +
             "experiments this was camera-attached. Leave empty to use the Unity world frame.")]
    public Transform referenceFrame;

    [Tooltip("Layers that count as support surfaces: jigs, hexapod platform, gripper-jaw capture regions. " +
             "Do NOT include the layer of the queried object's own collider.")]
    public LayerMask supportMask = ~0;

    [Tooltip("Y (reference frame) of the plane the rays start from; must lie above every support surface.")]
    public float rayOriginHeight = 0.5f;

    [Tooltip("Spacing d between the central ray and each offset ray of the L-pattern (scene units).")]
    public float raySpacing = 0.002f;

    [Tooltip("Maximum ray length (scene units).")]
    public float maxDistance = 1f;

    [Tooltip("Reject a query when the three rays do not all hit the same collider (e.g. an offset ray falls off " +
             "the edge of a small support); the roll/pitch would otherwise be meaningless.")]
    public bool requireSameSurface = true;

    public bool drawDebugRays = true;

    /// <summary>Query the support beneath (x, z), with the L-pattern aligned to yawDeg.</summary>
    public bool TryQuery(float x, float z, float yawDeg, out SupportSample sample)
    {
        sample = default(SupportSample);
        float d = raySpacing;
        float a = yawDeg * Mathf.Deg2Rad;
        float ux = Mathf.Cos(a), uz = -Mathf.Sin(a);   // Ry(yaw) * X
        float vx = Mathf.Sin(a), vz = Mathf.Cos(a);    // Ry(yaw) * Z

        if (!CastDown(x, z, out RaycastHit h0)) return false;
        if (!CastDown(x + d * ux, z + d * uz, out RaycastHit hu)) return false;
        if (!CastDown(x + d * vx, z + d * vz, out RaycastHit hv)) return false;

        if (requireSameSurface && (hu.collider != h0.collider || hv.collider != h0.collider))
            return false;

        Vector3 p0 = ToFrame(h0.point);
        Vector3 pu = ToFrame(hu.point);
        Vector3 pv = ToFrame(hv.point);

        sample.height = p0.y;
        // Unity: Euler(0,0,theta)*X rises as tan(theta); Euler(phi,0,0)*Z falls as tan(phi).
        sample.pitch = Mathf.Atan2(pu.y - p0.y, d) * Mathf.Rad2Deg;
        sample.roll = -Mathf.Atan2(pv.y - p0.y, d) * Mathf.Rad2Deg;
        sample.normal = Vector3.Cross(pv - p0, pu - p0).normalized;   // +Y for a flat support
        sample.surface = h0.collider;
        return true;
    }

    bool CastDown(float x, float z, out RaycastHit hit)
    {
        Vector3 origin = FromFrame(new Vector3(x, rayOriginHeight, z));
        Vector3 dir = referenceFrame ? -referenceFrame.up : Vector3.down;
        bool ok = Physics.Raycast(origin, dir, out hit, maxDistance, supportMask, QueryTriggerInteraction.Collide);
        if (drawDebugRays)
            Debug.DrawRay(origin, dir * (ok ? hit.distance : maxDistance), ok ? Color.green : Color.red, 0.1f);
        return ok;
    }

    // The reference frame is assumed to have unit scale.
    Vector3 ToFrame(Vector3 p) => referenceFrame ? referenceFrame.InverseTransformPoint(p) : p;
    Vector3 FromFrame(Vector3 p) => referenceFrame ? referenceFrame.TransformPoint(p) : p;
}
