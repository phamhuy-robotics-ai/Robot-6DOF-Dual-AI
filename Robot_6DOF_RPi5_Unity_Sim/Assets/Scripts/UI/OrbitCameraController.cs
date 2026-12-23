using UnityEngine;
using UnityEngine.EventSystems;

namespace HuyRobotics.Sim
{
    public enum CameraViewPreset
    {
        Overview = 0,
        TopDown = 1,
        TrayCloseUp = 2,
        WristOv5647 = 3
    }

    /// <summary>
    /// Smooth orbit/zoom/pan camera controller for the 60x60 cm workbench with 4 presets
    /// (Overview, Top-Down, Tray Close-Up, and Eye-in-Hand OV5647 Wrist view).
    /// Automatically ignores pointer drags over uGUI panels.
    /// </summary>
    public sealed class OrbitCameraController : MonoBehaviour
    {
        [SerializeField] private Camera targetCamera;
        [SerializeField] private WristCameraController wristCameraController;
        [SerializeField] private Vector3 focusPoint = new Vector3(0.30f, 0.05f, 0.30f);
        [SerializeField] private float yawDeg = -32f;
        [SerializeField] private float pitchDeg = 42f;
        [SerializeField] private float distance = 0.96f;
        [SerializeField] private float orthoSize = 0.36f;

        private CameraViewPreset activePreset = CameraViewPreset.Overview;
        private Vector3 lastMousePosition;
        private bool isOrbiting;
        private bool isPanning;

        public CameraViewPreset ActivePreset => activePreset;
        public Camera TargetCamera => targetCamera;

        public void Configure(Camera mainCam, WristCameraController wristCam)
        {
            targetCamera = mainCam;
            wristCameraController = wristCam;
        }

        private void Awake()
        {
            if (targetCamera == null) targetCamera = Camera.main;
            if (wristCameraController == null) wristCameraController = FindFirstObjectByType<WristCameraController>();
        }

        private void Start()
        {
            ApplyPreset(CameraViewPreset.Overview);
        }

        public void ApplyPreset(CameraViewPreset preset)
        {
            if (targetCamera == null) targetCamera = Camera.main;
            if (targetCamera == null) return;

            activePreset = preset;
            switch (preset)
            {
                case CameraViewPreset.Overview:
                    focusPoint = new Vector3(0.30f, 0.055f, 0.30f);
                    yawDeg = -32f;
                    pitchDeg = 42f;
                    distance = 0.96f;
                    targetCamera.orthographic = false;
                    targetCamera.fieldOfView = 38f;
                    targetCamera.nearClipPlane = 0.02f;
                    targetCamera.farClipPlane = 8f;
                    ApplyOrbitTransform();
                    break;

                case CameraViewPreset.TopDown:
                    focusPoint = new Vector3(0.30f, 0.0f, 0.30f);
                    yawDeg = 0f;
                    pitchDeg = 89.5f;
                    distance = 0.95f;
                    orthoSize = 0.36f;
                    targetCamera.orthographic = true;
                    targetCamera.orthographicSize = orthoSize;
                    targetCamera.nearClipPlane = 0.02f;
                    targetCamera.farClipPlane = 8f;
                    ApplyOrbitTransform();
                    break;

                case CameraViewPreset.TrayCloseUp:
                    focusPoint = new Vector3(0.30f, 0.02f, 0.435f);
                    yawDeg = -14f;
                    pitchDeg = 55f;
                    distance = 0.40f;
                    targetCamera.orthographic = false;
                    targetCamera.fieldOfView = 38f;
                    targetCamera.nearClipPlane = 0.015f;
                    targetCamera.farClipPlane = 6f;
                    ApplyOrbitTransform();
                    break;

                case CameraViewPreset.WristOv5647:
                    targetCamera.orthographic = false;
                    targetCamera.fieldOfView = WristCameraController.Ov5647VerticalFov;
                    targetCamera.nearClipPlane = 0.015f;
                    targetCamera.farClipPlane = 3f;
                    FollowWristCamera();
                    break;
            }
        }

        private void LateUpdate()
        {
            if (targetCamera == null) return;

            if (activePreset == CameraViewPreset.WristOv5647)
            {
                FollowWristCamera();
                return;
            }

            bool overUi = EventSystem.current != null && EventSystem.current.IsPointerOverGameObject();

            if (Input.GetMouseButtonDown(1) && !overUi)
            {
                isOrbiting = true;
                lastMousePosition = Input.mousePosition;
            }
            if (Input.GetMouseButtonUp(1)) isOrbiting = false;

            if (Input.GetMouseButtonDown(2) && !overUi)
            {
                isPanning = true;
                lastMousePosition = Input.mousePosition;
            }
            if (Input.GetMouseButtonUp(2)) isPanning = false;

            if (isOrbiting && Input.GetMouseButton(1))
            {
                Vector3 delta = Input.mousePosition - lastMousePosition;
                lastMousePosition = Input.mousePosition;
                yawDeg += delta.x * 0.32f;
                pitchDeg = Mathf.Clamp(pitchDeg - delta.y * 0.28f, 12f, 89f);
                if (targetCamera.orthographic && pitchDeg < 85f)
                {
                    targetCamera.orthographic = false;
                    targetCamera.fieldOfView = 38f;
                }
            }
            else if (isPanning && Input.GetMouseButton(2))
            {
                Vector3 delta = Input.mousePosition - lastMousePosition;
                lastMousePosition = Input.mousePosition;
                float scale = (targetCamera.orthographic ? orthoSize : distance) * 0.0014f;
                Vector3 right = targetCamera.transform.right;
                Vector3 forward = Vector3.ProjectOnPlane(targetCamera.transform.forward, Vector3.up).normalized;
                if (forward.sqrMagnitude < 0.01f) forward = Vector3.forward;
                focusPoint -= right * (delta.x * scale) + forward * (delta.y * scale);
                focusPoint.x = Mathf.Clamp(focusPoint.x, 0.0f, 0.60f);
                focusPoint.y = Mathf.Clamp(focusPoint.y, 0.0f, 0.35f);
                focusPoint.z = Mathf.Clamp(focusPoint.z, 0.0f, 0.60f);
            }

            if (!overUi)
            {
                float scroll = Input.mouseScrollDelta.y;
                if (Mathf.Abs(scroll) > 0.001f)
                {
                    if (targetCamera.orthographic)
                    {
                        orthoSize = Mathf.Clamp(orthoSize - scroll * 0.03f, 0.16f, 0.65f);
                        targetCamera.orthographicSize = orthoSize;
                    }
                    else
                    {
                        distance = Mathf.Clamp(distance - scroll * 0.07f, 0.24f, 1.80f);
                    }
                }
            }

            ApplyOrbitTransform();
        }

        private void ApplyOrbitTransform()
        {
            Quaternion rot = Quaternion.Euler(pitchDeg, yawDeg, 0f);
            Vector3 offset = rot * new Vector3(0f, 0f, -distance);
            targetCamera.transform.position = focusPoint + offset;
            targetCamera.transform.LookAt(focusPoint, Vector3.up);
        }

        private void FollowWristCamera()
        {
            if (wristCameraController == null) wristCameraController = FindFirstObjectByType<WristCameraController>();
            if (wristCameraController != null && wristCameraController.WristCamera != null)
            {
                Transform src = wristCameraController.WristCamera.transform;
                targetCamera.transform.position = src.position;
                targetCamera.transform.rotation = src.rotation;
            }
        }
    }
}
