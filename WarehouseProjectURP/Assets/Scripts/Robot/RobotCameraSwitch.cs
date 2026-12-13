using UnityEngine;

/// <summary>
/// F3 cycles the Game view's camera through three views, so a recording follows the robot without the mouse:
/// free (the scene's own camera: the free-fly SimpleCameraController where there is one, else the static camera back in its place) -> chase (behind and above the robot, turning with it) ->
/// high (higher and steeper, to see the robot, the people and the gaps between them) -> free.
/// The following is <see cref="FollowCamera"/> on the same camera, which moves in front of a rack that would hide the
/// robot; the robot's own parts (the arm's mast) never pull it in. While a person drives the worker (F2, ADR-071) the
/// camera is theirs and F3 does nothing. Added to the robot at Play by RobotPosePublisher, in every scene; it changes
/// only the camera, never the robot, the scan or a run.
/// </summary>
[DisallowMultipleComponent]
public class RobotCameraSwitch : MonoBehaviour
{
    public KeyCode toggleKey = KeyCode.F3;
    public float worldScale = 4f;
    [Tooltip("Chase view: behind the robot, above it, robot metres.")]
    public float chaseBackM = 1.4f;
    public float chaseUpM = 0.9f;
    [Tooltip("High view: behind the robot, above it, robot metres.")]
    public float highBackM = 1.6f;
    public float highUpM = 3.2f;
    [Tooltip("Seconds the view name stays in the corner of the Game view after F3.")]
    public float hintSeconds = 2f;

    public enum View { Free, Chase, High }
    public View Current { get; private set; } = View.Free;

    private DiffDriveController drive;
    private Behaviour freeCamera;
    private FollowCamera follow;
    private float hintUntil = -1f;
    private Camera followed;
    private Vector3 homePos;
    private Quaternion homeRot;
    private bool hasHome;

    void Start()
    {
        drive = GetComponent<DiffDriveController>();
        if (drive == null) drive = GetComponentInChildren<DiffDriveController>();
    }

    void Update()
    {
        if (!Input.GetKeyDown(toggleKey)) return;
        if (PersonDriving())
        {
            Debug.Log("RobotCameraSwitch: the camera follows the human-driven worker (F2); F3 does nothing until F2 is off.");
            return;
        }
        SetView(Next(Current));
    }

    /// <summary>The view after this one: Free, Chase, High, then Free again.</summary>
    public static View Next(View v)
    {
        return v == View.Free ? View.Chase : (v == View.Chase ? View.High : View.Free);
    }

    public void SetView(View view)
    {
        Transform body = drive != null && drive.BaseBody != null ? drive.BaseBody : transform;
        if (view == View.Free)
        {
            if (follow != null) follow.enabled = false;
            if (freeCamera != null) freeCamera.enabled = true;   // its OnEnable takes the camera's current pose
            else if (followed != null && hasHome) followed.transform.SetPositionAndRotation(homePos, homeRot);   // a static camera goes back
        }
        else
        {
            if (freeCamera == null) freeCamera = FindFreeCamera();
            Camera cam = freeCamera != null ? freeCamera.GetComponent<Camera>() : null;
            if (cam == null) cam = Camera.main;
            if (cam == null) cam = GameViewCamera();   // the operations scene's camera is not tagged MainCamera
            if (cam == null)
            {
                Debug.LogWarning("RobotCameraSwitch: no camera to follow the robot with.");
                return;
            }
            if (followed != cam)
            {
                followed = cam;
                homePos = cam.transform.position;
                homeRot = cam.transform.rotation;
                hasHome = true;
            }
            if (freeCamera != null) freeCamera.enabled = false;
            follow = cam.GetComponent<FollowCamera>();
            if (follow == null) follow = cam.gameObject.AddComponent<FollowCamera>();
            follow.target = body;
            follow.ignoreRoot = transform;
            follow.worldScale = worldScale;
            follow.backM = view == View.Chase ? chaseBackM : highBackM;
            follow.upM = view == View.Chase ? chaseUpM : highUpM;
            follow.lookAtM = view == View.Chase ? 0.35f : 0f;
            follow.enabled = true;
            follow.Snap();
        }
        Current = view;
        hintUntil = Time.unscaledTime + hintSeconds;
        Debug.Log("RobotCameraSwitch: camera " + view + " (" + toggleKey + " for the next view).");
    }

    void OnGUI()
    {
        if (Time.unscaledTime > hintUntil) return;
        GUI.Label(new Rect(10f, 34f, 420f, 22f), "Camera: " + Current + " (" + toggleKey + ": free / chase / high)");
    }

    private static bool PersonDriving()
    {
        AvatarModeSwitch avatar = FindObjectOfType<AvatarModeSwitch>();
        return avatar != null && avatar.IsDriving;
    }

    /// <summary>The enabled camera that draws to the Game view (display 1, no render texture), the highest depth first.</summary>
    private static Camera GameViewCamera()
    {
        Camera best = null;
        foreach (Camera c in Camera.allCameras)
        {
            if (c == null || !c.enabled || c.targetTexture != null || c.targetDisplay != 0) continue;
            if (best == null || c.depth > best.depth) best = c;
        }
        return best;
    }

    /// <summary>The free-fly camera script, matched by type name (it lives in Assembly-CSharp, which this assembly cannot name).</summary>
    private static Behaviour FindFreeCamera()
    {
        foreach (MonoBehaviour b in FindObjectsOfType<MonoBehaviour>())
        {
            if (b != null && b.GetType().Name == "SimpleCameraController") return b;
        }
        return null;
    }
}
