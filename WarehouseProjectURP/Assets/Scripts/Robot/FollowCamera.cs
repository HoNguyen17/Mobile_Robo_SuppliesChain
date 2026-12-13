using UnityEngine;

/// <summary>
/// ADR-071: a third-person camera behind the human-driven worker, so the driver sees the worker and the robot ahead.
/// It follows the target's heading with exponential smoothing and moves in front of a rack or wall that would hide
/// the target. Distances are robot metres; <see cref="worldScale"/> turns them into Unity units.
/// </summary>
[DisallowMultipleComponent]
public class FollowCamera : MonoBehaviour
{
    public Transform target;
    public float worldScale = 4f;
    [Tooltip("Behind the target, robot metres.")]
    public float backM = 1.6f;
    [Tooltip("Above the target's centre, robot metres.")]
    public float upM = 1.2f;
    [Tooltip("Look at this height above the target's centre, robot metres.")]
    public float lookAtM = 0.35f;
    [Tooltip("Follow rate, 1/s (higher is stiffer).")]
    public float followRate = 8f;
    [Tooltip("Move the camera in front of a rack or wall between it and the target.")]
    public bool avoidClipping = true;
    [Tooltip("Colliders under this transform never pull the camera in (the robot's own parts, such as the arm's mast). None: only the target's children.")]
    public Transform ignoreRoot;

    private readonly RaycastHit[] hits = new RaycastHit[16];

    /// <summary>Jump to the follow pose at once (when the camera is handed over).</summary>
    public void Snap()
    {
        if (target == null) return;
        Vector3 look;
        transform.position = Desired(out look);
        transform.rotation = Quaternion.LookRotation(look - transform.position);
    }

    void LateUpdate()
    {
        if (target == null) return;
        Vector3 look;
        Vector3 desired = Desired(out look);
        transform.position = Vector3.Lerp(transform.position, desired, AvatarMotion.FollowWeight(followRate, Time.deltaTime));
        Vector3 view = look - transform.position;
        if (view.sqrMagnitude > 1e-6f) transform.rotation = Quaternion.LookRotation(view);
    }

    private Vector3 Desired(out Vector3 look)
    {
        look = target.position + Vector3.up * (lookAtM * worldScale);
        Vector3 desired = AvatarMotion.CameraPosition(target.position, target.eulerAngles.y, backM, upM, worldScale);
        if (!avoidClipping) return desired;
        Vector3 ray = desired - look;
        float length = ray.magnitude;
        if (length < 1e-4f) return desired;
        int count = Physics.RaycastNonAlloc(look, ray / length, hits, length, Physics.DefaultRaycastLayers,
                                            QueryTriggerInteraction.Ignore);
        float nearest = length;
        for (int i = 0; i < count; i++)
        {
            Collider c = hits[i].collider;
            if (c == null || c.transform.IsChildOf(target)) continue;
            if (ignoreRoot != null && c.transform.IsChildOf(ignoreRoot)) continue;
            if (c.GetComponentInParent<ArticulationBody>() != null) continue;   // the robot passing behind
            if (c.attachedRigidbody != null && c.attachedRigidbody.isKinematic && c.CompareTag("NPC")) continue;
            if (hits[i].distance < nearest) nearest = hits[i].distance;
        }
        float keep = Mathf.Max(0f, nearest - 0.3f);
        return look + ray / length * keep;
    }
}
