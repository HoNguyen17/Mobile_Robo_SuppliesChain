using UnityEngine;

/// <summary>
/// ADR-071: F2 hands the keyboard to the human-driven worker and back. While it is on:
/// - the free-fly camera (SimpleCameraController, in Assembly-CSharp, so it is found by type name) is switched off and
///   a <see cref="FollowCamera"/> on the same camera follows the worker;
/// - the navigator's debug keys (T, H, S) are muted, so S walks backwards instead of stopping the robot;
/// - R puts the worker back at its spawn pose.
/// F2 again restores all of it and takes the worker out of the scene. Lives on its own GameObject, created by the
/// ScenarioLoader, outside the scenario container that every reset destroys.
/// </summary>
[DisallowMultipleComponent]
public class AvatarModeSwitch : MonoBehaviour
{
    public HumanAvatar avatar;
    public KeyCode toggleKey = KeyCode.F2;
    public KeyCode respawnKey = KeyCode.R;
    [Tooltip("Show the key help in the corner of the Game view while the worker is driven.")]
    public bool showHint = true;

    private Behaviour cameraController;
    private FollowCamera follow;
    private TurtleBotNavigator navigator;
    private bool navigatorKeysWere;

    /// <summary>True while a person drives the worker.</summary>
    public bool IsDriving { get { return avatar != null && avatar.Active; } }

    void Awake()
    {
        if (!AvatarMotion.KeyAllowed(toggleKey))
        {
            Debug.LogWarning("AvatarModeSwitch: " + toggleKey + " is already used in Play; F2 toggles the human-driven worker.");
            toggleKey = KeyCode.F2;
        }
        if (!AvatarMotion.KeyAllowed(respawnKey) || respawnKey == toggleKey)
        {
            Debug.LogWarning("AvatarModeSwitch: " + respawnKey + " is already used; R respawns the human-driven worker.");
            respawnKey = KeyCode.R;
        }
    }

    void Update()
    {
        if (avatar == null) return;
        if (Input.GetKeyDown(toggleKey)) SetDriving(!avatar.Active);
        if (avatar.Active && Input.GetKeyDown(respawnKey))
        {
            avatar.Respawn();
            if (follow != null) follow.Snap();
        }
    }

    /// <summary>Starts or stops driving (what F2 does).</summary>
    public void SetDriving(bool on)
    {
        if (avatar == null || on == avatar.Active) return;
        if (on)
        {
            avatar.SetDriven(true);
            cameraController = FindCameraController();
            Camera cam = cameraController != null ? cameraController.GetComponent<Camera>() : null;
            if (cam == null) cam = Camera.main;
            if (cameraController != null) cameraController.enabled = false;
            if (cam != null)
            {
                follow = cam.GetComponent<FollowCamera>();
                if (follow == null) follow = cam.gameObject.AddComponent<FollowCamera>();
                follow.target = avatar.transform;
                follow.worldScale = avatar.worldScale;
                follow.enabled = true;
                follow.Snap();
            }
            navigator = FindObjectOfType<TurtleBotNavigator>();
            if (navigator != null)
            {
                navigatorKeysWere = navigator.enableDebugKeys;
                navigator.enableDebugKeys = false;
            }
            Debug.Log("AvatarModeSwitch: human-driven worker ON (WASD walk, Q/E or right mouse turn, " + respawnKey +
                      " respawn, " + toggleKey + " off).");
        }
        else
        {
            avatar.SetDriven(false);
            Restore();
            Debug.Log("AvatarModeSwitch: human-driven worker OFF (taken out of the scene; camera and navigator keys back).");
        }
    }

    private void Restore()
    {
        if (follow != null) follow.enabled = false;
        if (cameraController != null) cameraController.enabled = true;   // its OnEnable takes the camera's current pose
        if (navigator != null) navigator.enableDebugKeys = navigatorKeysWere;
        cameraController = null;
        navigator = null;
    }

    void OnDisable()
    {
        if (avatar != null && avatar.Active)
        {
            avatar.SetDriven(false);
            Restore();
        }
    }

    void OnGUI()
    {
        if (!showHint || !IsDriving) return;
        GUI.Label(new Rect(10f, 10f, 640f, 22f),
                  "Human-driven worker: WASD walk, Q/E or right mouse turn, " + respawnKey + " respawn, " + toggleKey + " exit");
    }

    /// <summary>The free-fly camera script, matched by type name (it lives in Assembly-CSharp, which this assembly cannot name).</summary>
    private static Behaviour FindCameraController()
    {
        foreach (MonoBehaviour b in FindObjectsOfType<MonoBehaviour>())
        {
            if (b != null && b.GetType().Name == "SimpleCameraController") return b;
        }
        return null;
    }
}
