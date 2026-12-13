using UnityEngine;

/// <summary>
/// Attached to each parallel gripper jaw rubber pad collider to verify genuine PhysX contact
/// and real normal clamping force before engaging the load-bearing ConfigurableJoint.
/// </summary>
[DisallowMultipleComponent]
public class GripperContactSensor : MonoBehaviour
{
    public string jawLabel = "Left";
    public GameObject activeContactObject { get; private set; }
    public float lastNormalForceUnityN { get; private set; }
    public Vector3 lastContactPoint { get; private set; }
    public float lastContactFixedTime { get; private set; } = -10f;

    private float maxImpulseThisStep = 0f;

    public bool IsTouching(GameObject target, float staleWindowSec = 0.12f)
    {
        if (target == null || activeContactObject == null) return false;
        if (Time.fixedTime - lastContactFixedTime > staleWindowSec) return false;
        return activeContactObject == target || activeContactObject.transform.IsChildOf(target.transform);
    }

    public void ResetReading()
    {
        activeContactObject = null;
        lastNormalForceUnityN = 0f;
        lastContactFixedTime = -10f;
        maxImpulseThisStep = 0f;
    }

    void FixedUpdate()
    {
        if (Time.fixedTime - lastContactFixedTime > 0.15f)
        {
            activeContactObject = null;
            lastNormalForceUnityN = 0f;
        }
        maxImpulseThisStep = 0f;
    }

    void OnCollisionEnter(Collision collision)
    {
        RecordContact(collision);
    }

    void OnCollisionStay(Collision collision)
    {
        RecordContact(collision);
    }

    void OnCollisionExit(Collision collision)
    {
        if (collision != null && collision.gameObject == activeContactObject)
        {
            activeContactObject = null;
            lastNormalForceUnityN = 0f;
        }
    }

    private void RecordContact(Collision collision)
    {
        if (collision == null || collision.gameObject == null) return;
        activeContactObject = collision.gameObject;
        lastContactFixedTime = Time.fixedTime;
        if (collision.contactCount > 0)
        {
            lastContactPoint = collision.GetContact(0).point;
        }
        float impulseMag = collision.impulse.magnitude;
        if (impulseMag >= maxImpulseThisStep)
        {
            maxImpulseThisStep = impulseMag;
            float dt = Mathf.Max(Time.fixedDeltaTime, 1e-4f);
            lastNormalForceUnityN = impulseMag / dt;
        }
    }
}
