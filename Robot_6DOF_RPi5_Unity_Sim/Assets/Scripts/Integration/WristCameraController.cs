using System;
using System.Collections.Generic;
using UnityEngine;

namespace HuyRobotics.Sim
{
    public struct VisionDetection
    {
        public int Id;
        public string Shape;
        public string Color;
        public bool ValidPair;
        public int TargetBin;
        public float Confidence;
        public Rect BboxPx;         // top-left pixel coordinates in 320x240
        public Vector2 CenterPx;    // grip pixel in 320x240 (top-left origin)
        public bool HasTableCm;
        public Vector2 TableCm;
    }

    /// <summary>
    /// Virtual OV5647 Wrist Camera (320x240, 41.4 deg VFOV) mounted on Arm.WristCameraMount.
    /// Supports 100% offline synthetic projection + C1-C4 Homography AND Live HTTP AI Bridge (127.0.0.1:8765)
    /// with seamless fallback when the Python bridge is offline.
    /// </summary>
    public sealed class WristCameraController : MonoBehaviour
    {
        public const int ImageWidth = 320;
        public const int ImageHeight = 240;
        public const float Ov5647VerticalFov = 41.4f;

        [SerializeField] private PickPlaceStateMachine machine;
        [SerializeField] private AIBridgeClient bridgeClient;
        [SerializeField] private bool useLiveBridge;
        [SerializeField] private float visionIntervalSec = 0.033f;
        [SerializeField] private float bridgeHealthIntervalSec = 4.0f;
        [SerializeField] private float staleThresholdMs = 1500f;

        private Camera wristCamera;
        private RenderTexture rawRenderTexture;
        private Texture2D readbackTexture;
        private Texture2D displayTexture;
        private Color32[] pixelBuffer;

        private readonly List<VisionDetection> detections = new List<VisionDetection>();
        private readonly List<VisionDetection> liveBridgeDetections = new List<VisionDetection>();
        private readonly Vector2[] calibPx = new Vector2[4];
        private bool hasCalibPx;
        private bool hasLiveBridgeResult;
        private long liveBridgeTimestampMs;

        private float nextVisionTime;
        private float nextHealthTime;
        private int frameCounter;
        private float fpsTimer;
        private int fpsFrames;

        public Camera WristCamera => wristCamera;
        public Texture2D DisplayTexture => displayTexture;
        public RenderTexture RawRenderTexture => rawRenderTexture;
        public IReadOnlyList<VisionDetection> Detections => detections;
        public float MeasuredFps { get; private set; }
        public long LastResultTimestampMs { get; private set; }
        public string ActiveModeLabel { get; private set; } = "Nội bộ (Offline)";
        public bool HasHomography => hasCalibPx;
        public bool IsResultStale => LastResultTimestampMs > 0 &&
            (DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() - LastResultTimestampMs) > staleThresholdMs;

        public bool UseLiveBridge
        {
            get => useLiveBridge;
            set
            {
                if (useLiveBridge == value) return;
                useLiveBridge = value;
                hasLiveBridgeResult = false;
                if (useLiveBridge && bridgeClient != null)
                {
                    bridgeClient.CheckHealth();
                    nextHealthTime = Time.unscaledTime + bridgeHealthIntervalSec;
                }
                UpdateModeLabel();
            }
        }

        public void Configure(PickPlaceStateMachine stateMachine, AIBridgeClient client)
        {
            machine = stateMachine;
            bridgeClient = client;
        }

        private void Awake()
        {
            EnsureInitialized();
        }

        private void OnEnable()
        {
            EnsureInitialized();
        }

        private void OnDestroy()
        {
            if (wristCamera != null)
            {
                wristCamera.targetTexture = null;
                Destroy(wristCamera.gameObject);
                wristCamera = null;
            }
            if (rawRenderTexture != null)
            {
                rawRenderTexture.Release();
                Destroy(rawRenderTexture);
                rawRenderTexture = null;
            }
            if (readbackTexture != null) { Destroy(readbackTexture); readbackTexture = null; }
            if (displayTexture != null) { Destroy(displayTexture); displayTexture = null; }
        }

        public void EnsureInitialized()
        {
            if (machine == null) machine = FindFirstObjectByType<PickPlaceStateMachine>();
            if (bridgeClient == null) bridgeClient = FindFirstObjectByType<AIBridgeClient>();

            if (rawRenderTexture == null)
            {
                rawRenderTexture = new RenderTexture(ImageWidth, ImageHeight, 16, RenderTextureFormat.ARGB32)
                {
                    name = "OV5647_RT_320x240",
                    filterMode = FilterMode.Bilinear
                };
                rawRenderTexture.Create();
            }

            if (readbackTexture == null)
                readbackTexture = new Texture2D(ImageWidth, ImageHeight, TextureFormat.RGBA32, false);

            if (displayTexture == null)
            {
                displayTexture = new Texture2D(ImageWidth, ImageHeight, TextureFormat.RGBA32, false)
                {
                    name = "OV5647_HUD_320x240",
                    filterMode = FilterMode.Bilinear
                };
                pixelBuffer = new Color32[ImageWidth * ImageHeight];
            }

            if (wristCamera == null && machine != null && machine.Arm != null && machine.Arm.WristCameraMount != null)
            {
                Transform mount = machine.Arm.WristCameraMount;
                Transform existing = mount.Find("OV5647 Virtual Camera");
                GameObject camObj = existing != null ? existing.gameObject : new GameObject("OV5647 Virtual Camera");
                camObj.transform.SetParent(mount, false);
                // Offset 9 mm in front of OV5647 PCB/lens along mount +Z so lens mesh never occludes view
                camObj.transform.localPosition = new Vector3(0f, 0f, 0.009f);
                camObj.transform.localRotation = Quaternion.identity;

                wristCamera = camObj.GetComponent<Camera>();
                if (wristCamera == null) wristCamera = camObj.AddComponent<Camera>();
                wristCamera.enabled = false; // Manual render in sync with capture interval
                wristCamera.fieldOfView = Ov5647VerticalFov;
                wristCamera.aspect = (float)ImageWidth / ImageHeight;
                wristCamera.nearClipPlane = 0.015f;
                wristCamera.farClipPlane = 2.5f;
                wristCamera.orthographic = false;
                wristCamera.clearFlags = CameraClearFlags.SolidColor;
                wristCamera.backgroundColor = new Color(0.08f, 0.11f, 0.16f, 1f);
                wristCamera.targetTexture = rawRenderTexture;
            }
        }

        private void Update()
        {
            if (wristCamera == null) EnsureInitialized();
            if (wristCamera == null) return;

            if (useLiveBridge && bridgeClient != null && Time.unscaledTime >= nextHealthTime)
            {
                nextHealthTime = Time.unscaledTime + bridgeHealthIntervalSec;
                if (!bridgeClient.IsConnected) bridgeClient.CheckHealth();
            }

            if (Time.unscaledTime >= nextVisionTime)
            {
                nextVisionTime = Time.unscaledTime + Mathf.Max(0.05f, visionIntervalSec);
                CaptureAndProcessFrame();
            }

            fpsTimer += Time.unscaledDeltaTime;
            if (fpsTimer >= 1.0f)
            {
                MeasuredFps = fpsFrames / fpsTimer;
                fpsFrames = 0;
                fpsTimer = 0f;
            }
        }

        /// <summary>
        /// Renders one 320x240 frame from the virtual OV5647 camera, computes offline or live detections,
        /// and draws bounding boxes + grip points directly onto DisplayTexture.
        /// </summary>
        public void CaptureAndProcessFrame()
        {
            EnsureInitialized();
            if (wristCamera == null || rawRenderTexture == null) return;

            frameCounter++;
            fpsFrames++;

            // Render live 3D view into 320x240 RenderTexture
            wristCamera.aspect = (float)ImageWidth / ImageHeight;
            wristCamera.targetTexture = rawRenderTexture;
            wristCamera.Render();

            RenderTexture prev = RenderTexture.active;
            RenderTexture.active = rawRenderTexture;
            readbackTexture.ReadPixels(new Rect(0, 0, ImageWidth, ImageHeight), 0, 0, false);
            readbackTexture.Apply(false, false);
            RenderTexture.active = prev;

            ProjectCalibrationMarkers();

            bool usingLiveFresh = useLiveBridge && bridgeClient != null && bridgeClient.IsConnected &&
                                  hasLiveBridgeResult &&
                                  (DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() - liveBridgeTimestampMs) <= staleThresholdMs;

            if (useLiveBridge && bridgeClient != null && !bridgeClient.IsVisionBusy)
            {
                byte[] png = readbackTexture.EncodeToPNG();
                Vector2[] markersArg = hasCalibPx ? (Vector2[])calibPx.Clone() : null;
                bridgeClient.InferVisionPng(png, frameCounter, markersArg, 0.55f, 0.40f, HandleBridgeVisionResponse);
            }

            if (usingLiveFresh)
            {
                detections.Clear();
                detections.AddRange(liveBridgeDetections);
                LastResultTimestampMs = liveBridgeTimestampMs;
            }
            else
            {
                ComputeOfflineDetections();
                LastResultTimestampMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
            }

            UpdateModeLabel();
            RenderOverlayTexture();
        }

        private void HandleBridgeVisionResponse(VisionInferResponse resp, string err)
        {
            if (resp == null || !resp.ok)
            {
                hasLiveBridgeResult = false;
                UpdateModeLabel();
                return;
            }

            liveBridgeDetections.Clear();
            if (resp.objects != null)
            {
                foreach (VisionObjectDto o in resp.objects)
                {
                    if (o == null) continue;
                    int[] b = (o.bbox_px != null && o.bbox_px.Length >= 4) ? o.bbox_px : o.box;
                    int[] c = (o.center_px != null && o.center_px.Length >= 2) ? o.center_px : o.grip_pixel;
                    if (b == null || b.Length < 4 || c == null || c.Length < 2) continue;

                    var det = new VisionDetection
                    {
                        Id = o.id,
                        Shape = o.shape ?? "unknown",
                        Color = o.color ?? "unknown",
                        ValidPair = o.valid_pair,
                        TargetBin = o.target_bin,
                        Confidence = o.conf > 0 ? o.conf : o.score,
                        BboxPx = Rect.MinMaxRect(b[0], b[1], b[2], b[3]),
                        CenterPx = new Vector2(c[0], c[1]),
                        HasTableCm = o.table_cm != null && o.table_cm.Length >= 2,
                        TableCm = (o.table_cm != null && o.table_cm.Length >= 2)
                            ? new Vector2(o.table_cm[0], o.table_cm[1])
                            : Vector2.zero
                    };
                    liveBridgeDetections.Add(det);
                }
            }

            hasLiveBridgeResult = true;
            liveBridgeTimestampMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
            UpdateModeLabel();
        }

        private void UpdateModeLabel()
        {
            if (!useLiveBridge)
            {
                ActiveModeLabel = "Nội bộ (Offline)";
            }
            else if (bridgeClient != null && bridgeClient.IsConnected)
            {
                ActiveModeLabel = $"HTTP 8765 ({bridgeClient.VisionMode})";
            }
            else
            {
                ActiveModeLabel = "Nội bộ (Bridge OFF)";
            }
        }

        private void ProjectCalibrationMarkers()
        {
            hasCalibPx = true;
            for (int i = 0; i < 4; i++)
            {
                Vector3 world = RobotConfig.DrawingToWorld(RobotConfig.MarkersCm[i], RobotConfig.TrayFloor);
                Vector3 vp = wristCamera.WorldToViewportPoint(world);
                if (vp.z <= 0.01f)
                {
                    hasCalibPx = false;
                    return;
                }
                // Convert Unity bottom-left viewport to standard top-left pixel coordinates
                calibPx[i] = new Vector2(vp.x * ImageWidth, (1f - vp.y) * ImageHeight);
            }
        }

        private void ComputeOfflineDetections()
        {
            detections.Clear();
            if (machine == null || machine.Spawner == null) return;

            double[] homography = null;
            bool hasH = hasCalibPx && AIBridgeClient.TryComputeHomography(calibPx, out homography);

            int nextId = 0;
            foreach (BlockEntity block in machine.Spawner.Blocks)
            {
                if (block == null || !block.isActiveAndEnabled || block.IsHeld) continue;
                if (!machine.Spawner.InTray(block.transform.position)) continue;

                Vector3 centerWorld = block.transform.position;
                Vector3 centerVp = wristCamera.WorldToViewportPoint(centerWorld);
                if (centerVp.z <= 0.02f || centerVp.x < 0.02f || centerVp.x > 0.98f || centerVp.y < 0.02f || centerVp.y > 0.98f)
                    continue;

                Renderer rend = block.GetComponent<Renderer>();
                Bounds bounds = rend != null ? rend.bounds : new Bounds(centerWorld, block.Size);
                if (!TryProjectBoundsToTopLeftPx(bounds, out Rect rectPx))
                    continue;

                Vector2 gripPx = new Vector2(
                    Mathf.Clamp(centerVp.x * ImageWidth, 0, ImageWidth - 1),
                    Mathf.Clamp((1f - centerVp.y) * ImageHeight, 0, ImageHeight - 1));

                Vector2 tableCm;
                if (hasH && AIBridgeClient.TryApplyHomography(homography, gripPx, out Vector2 hCm))
                    tableCm = hCm;
                else
                    tableCm = RobotConfig.WorldToDrawing(centerWorld);

                string shapeId = RobotConfig.ShapeId(block.Shape);
                string colorId = RobotConfig.ColorId(block.Color);
                detections.Add(new VisionDetection
                {
                    Id = nextId++,
                    Shape = shapeId,
                    Color = colorId,
                    ValidPair = VoiceCommandRouter.IsValidBlockPair(shapeId, colorId),
                    TargetBin = (int)block.Shape,
                    Confidence = 0.96f,
                    BboxPx = rectPx,
                    CenterPx = gripPx,
                    HasTableCm = true,
                    TableCm = new Vector2((float)Math.Round(tableCm.x, 1), (float)Math.Round(tableCm.y, 1))
                });
            }
        }

        private bool TryProjectBoundsToTopLeftPx(Bounds b, out Rect rect)
        {
            float minX = ImageWidth, minY = ImageHeight, maxX = 0f, maxY = 0f;
            Vector3 c = b.center;
            Vector3 e = b.extents;
            int valid = 0;

            for (int dx = -1; dx <= 1; dx += 2)
            for (int dy = -1; dy <= 1; dy += 2)
            for (int dz = -1; dz <= 1; dz += 2)
            {
                Vector3 corner = new Vector3(c.x + dx * e.x, c.y + dy * e.y, c.z + dz * e.z);
                Vector3 vp = wristCamera.WorldToViewportPoint(corner);
                if (vp.z <= 0.01f) continue;
                float px = vp.x * ImageWidth;
                float py = (1f - vp.y) * ImageHeight;
                if (px < minX) minX = px;
                if (px > maxX) maxX = px;
                if (py < minY) minY = py;
                if (py > maxY) maxY = py;
                valid++;
            }

            if (valid < 4)
            {
                rect = default;
                return false;
            }

            minX = Mathf.Clamp(minX, 0f, ImageWidth - 1f);
            minY = Mathf.Clamp(minY, 0f, ImageHeight - 1f);
            maxX = Mathf.Clamp(maxX, 1f, ImageWidth - 1f);
            maxY = Mathf.Clamp(maxY, 1f, ImageHeight - 1f);
            if (maxX - minX < 4f || maxY - minY < 4f)
            {
                rect = default;
                return false;
            }

            rect = Rect.MinMaxRect(minX, minY, maxX, maxY);
            return true;
        }

        private void RenderOverlayTexture()
        {
            Color32[] src = readbackTexture.GetPixels32();
            if (src == null || src.Length != pixelBuffer.Length) return;
            Array.Copy(src, pixelBuffer, pixelBuffer.Length);

            // Draw calibration marker crosshairs C1..C4 when visible inside viewport
            if (hasCalibPx)
            {
                var markerCol = new Color32(0, 235, 255, 255);
                for (int i = 0; i < 4; i++)
                {
                    int mx = Mathf.RoundToInt(calibPx[i].x);
                    int my = Mathf.RoundToInt(calibPx[i].y);
                    if (mx >= 4 && mx < ImageWidth - 4 && my >= 4 && my < ImageHeight - 4)
                        DrawCross(mx, my, 4, markerCol);
                }
            }

            // Draw bounding box + corner accents + red grip center for each detected block
            foreach (VisionDetection det in detections)
            {
                Color32 boxCol = ShapeHudColor(det.Shape);
                int x1 = Mathf.Clamp(Mathf.RoundToInt(det.BboxPx.xMin), 2, ImageWidth - 3);
                int y1 = Mathf.Clamp(Mathf.RoundToInt(det.BboxPx.yMin), 2, ImageHeight - 3);
                int x2 = Mathf.Clamp(Mathf.RoundToInt(det.BboxPx.xMax), 2, ImageWidth - 3);
                int y2 = Mathf.Clamp(Mathf.RoundToInt(det.BboxPx.yMax), 2, ImageHeight - 3);

                DrawRectOutline(x1, y1, x2, y2, boxCol, 2);
                int gx = Mathf.Clamp(Mathf.RoundToInt(det.CenterPx.x), 3, ImageWidth - 4);
                int gy = Mathf.Clamp(Mathf.RoundToInt(det.CenterPx.y), 3, ImageHeight - 4);
                DrawFilledCircle(gx, gy, 3, new Color32(255, 48, 48, 255));
            }

            // Subtle center reticle for AI visual tracking reference
            DrawCross(ImageWidth / 2, ImageHeight / 2, 5, new Color32(255, 255, 255, 160));

            displayTexture.SetPixels32(pixelBuffer);
            displayTexture.Apply(false, false);
        }

        public static Color32 ShapeHudColor(string shape) => shape switch
        {
            // Exact RGB HUD colors from docs/vision_voice_sim_spec.md section 1.2
            "chu_nhat" => new Color32(255, 180, 40, 255),
            "tam_giac" => new Color32(90, 215, 65, 255),
            "tru_tron" => new Color32(55, 165, 255, 255),
            "vuong" => new Color32(235, 95, 210, 255),
            _ => new Color32(220, 220, 220, 255)
        };

        private void SetPixelTopLeft(int x, int yTopLeft, Color32 color)
        {
            if (x < 0 || x >= ImageWidth || yTopLeft < 0 || yTopLeft >= ImageHeight) return;
            int yBottomLeft = ImageHeight - 1 - yTopLeft;
            pixelBuffer[yBottomLeft * ImageWidth + x] = color;
        }

        private void DrawRectOutline(int x1, int y1, int x2, int y2, Color32 col, int thickness)
        {
            for (int t = 0; t < thickness; t++)
            {
                for (int x = x1; x <= x2; x++)
                {
                    SetPixelTopLeft(x, y1 + t, col);
                    SetPixelTopLeft(x, y2 - t, col);
                }
                for (int y = y1; y <= y2; y++)
                {
                    SetPixelTopLeft(x1 + t, y, col);
                    SetPixelTopLeft(x2 - t, y, col);
                }
            }
        }

        private void DrawCross(int cx, int cy, int half, Color32 col)
        {
            for (int d = -half; d <= half; d++)
            {
                SetPixelTopLeft(cx + d, cy, col);
                SetPixelTopLeft(cx, cy + d, col);
            }
        }

        private void DrawFilledCircle(int cx, int cy, int r, Color32 col)
        {
            int r2 = r * r;
            for (int dy = -r; dy <= r; dy++)
            for (int dx = -r; dx <= r; dx++)
            {
                if (dx * dx + dy * dy <= r2)
                    SetPixelTopLeft(cx + dx, cy + dy, col);
            }
        }
    }
}
