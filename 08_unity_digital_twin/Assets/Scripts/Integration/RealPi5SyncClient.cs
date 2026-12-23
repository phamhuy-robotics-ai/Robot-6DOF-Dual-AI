using System;
using System.Collections.Concurrent;
using System.Net.Http;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;

namespace HuyRobotics.Sim
{
    [Serializable]
    internal sealed class Pi5CalibMiniDto
    {
        public int grip_open = 121;
        public int grip_close = 40;
    }

    [Serializable]
    internal sealed class Pi5StateDto
    {
        public bool stm32_connected;
        public bool camera_ok;
        public bool voice_ok;
        public float fps;
        public int[] angles;
        public string note;
        public string busy_task;
        public string voice_banner;
        public Pi5CalibMiniDto calib;
    }

    /// <summary>
    /// Real-Time Digital Twin Sync Client: polls Raspberry Pi 5 Web App (`GET /api/state`) at ~12 Hz
    /// and smoothly mirrors the physical 6-DOF Brazo 4.0 servo angles [S1..S6] onto the 3D Unity arm.
    /// Zero frame drops (async HttpClient) and gracefully pauses local simulation while Sync is active.
    /// </summary>
    public sealed class RealPi5SyncClient : MonoBehaviour
    {
        [SerializeField] private string pi5BaseUrl = "http://192.168.2.12:8080";
        [SerializeField] private float pollIntervalSec = 0.08f;
        [SerializeField] private float smoothSpeed = 16f;
        [SerializeField] private PickPlaceStateMachine machine;
        [SerializeField] private RobotArm6DOF arm;

        private readonly ConcurrentQueue<Action> mainQueue = new ConcurrentQueue<Action>();
        private HttpClient http;
        private CancellationTokenSource cts;
        private int inFlight;
        private float nextPollTime;
        private bool hasTargetPose;
        private JointPose targetPose = RobotConfig.Home;
        private JointPose currentPose = RobotConfig.Home;

        public string Pi5BaseUrl
        {
            get => pi5BaseUrl;
            set => pi5BaseUrl = string.IsNullOrWhiteSpace(value) ? "http://192.168.2.12:8080" : value.Trim().TrimEnd('/');
        }

        public bool SyncEnabled { get; private set; }
        public bool IsConnected { get; private set; }
        public int[] LastRawServoAngles { get; private set; } = { 90, 90, 90, 139, 90, 121 };
        public string LastNote { get; private set; } = "";
        public float LastFps { get; private set; }
        public bool LastStm32Ok { get; private set; }
        public string StatusSummary { get; private set; } = "Pi 5 Sync: OFF";

        public event Action<bool, string> OnSyncStatusChanged;

        public void Configure(PickPlaceStateMachine stateMachine, RobotArm6DOF robotArm = null)
        {
            machine = stateMachine;
            arm = robotArm != null ? robotArm : (stateMachine != null ? stateMachine.Arm : null);
        }

        private void OnEnable()
        {
            if (machine == null) machine = FindFirstObjectByType<PickPlaceStateMachine>();
            if (arm == null && machine != null) arm = machine.Arm;
            if (arm == null) arm = FindFirstObjectByType<RobotArm6DOF>();

            cts = new CancellationTokenSource();
            http = new HttpClient { Timeout = TimeSpan.FromSeconds(1.2) };
            if (arm != null) currentPose = arm.Pose;
        }

        private void OnDisable()
        {
            SetSyncEnabled(false);
            cts?.Cancel();
            cts?.Dispose();
            cts = null;
            http?.Dispose();
            http = null;
            Interlocked.Exchange(ref inFlight, 0);
        }

        public void SetSyncEnabled(bool enabled)
        {
            if (SyncEnabled == enabled) return;
            SyncEnabled = enabled;
            if (machine != null) machine.ExternalTwinSync = enabled;

            if (!enabled)
            {
                IsConnected = false;
                hasTargetPose = false;
                StatusSummary = "Pi 5 Sync: OFF (Mô phỏng cục bộ)";
                OnSyncStatusChanged?.Invoke(false, StatusSummary);
            }
            else
            {
                if (arm != null) currentPose = arm.Pose;
                nextPollTime = 0f;
                StatusSummary = $"Pi 5 Sync: Đang kết nối {pi5BaseUrl}...";
                OnSyncStatusChanged?.Invoke(false, StatusSummary);
            }
        }

        public void ToggleSync() => SetSyncEnabled(!SyncEnabled);

        /// <summary>
        /// Convert physical STM32/PCA9685 servo angles [S1..S6] (0..180 deg) to Unity Brazo 4.0 JointPose.
        /// Matches `kinematics_control.py` servo_to_kinematic_deg() 1:1 on the real hardware!
        /// </summary>
        public static JointPose RealServoToUnityPose(int[] s, int gripOpen = 121, int gripClose = 40)
        {
            if (s == null || s.Length < 6) return RobotConfig.Home;
            float j1 = Mathf.Clamp(-(s[0] - 90f), RobotConfig.Joints[0].Min, RobotConfig.Joints[0].Max);
            float j2 = Mathf.Clamp(s[1] + 10f, RobotConfig.Joints[1].Min, RobotConfig.Joints[1].Max);
            float j3 = Mathf.Clamp(-(s[2] + 55f), RobotConfig.Joints[2].Min, RobotConfig.Joints[2].Max);
            float j4 = Mathf.Clamp(s[3] - 139f, RobotConfig.Joints[3].Min, RobotConfig.Joints[3].Max);
            float j5 = Mathf.Clamp(s[4] - 120f, RobotConfig.Joints[4].Min, RobotConfig.Joints[4].Max);

            float tGrip = gripOpen != gripClose
                ? Mathf.Clamp01(Mathf.InverseLerp(gripClose, gripOpen, s[5]))
                : Mathf.Clamp01(s[5] / 180f);
            float j6 = Mathf.Lerp(RobotConfig.ClosedGripper, RobotConfig.OpenGripper, tGrip);
            return new JointPose(j1, j2, j3, j4, j5, j6);
        }

        private void Update()
        {
            while (mainQueue.TryDequeue(out Action act))
            {
                try { act?.Invoke(); } catch (Exception ex) { Debug.LogWarning($"[Pi5Sync] {ex.Message}"); }
            }

            if (!SyncEnabled) return;

            if (Time.unscaledTime >= nextPollTime && Interlocked.CompareExchange(ref inFlight, 1, 0) == 0)
            {
                nextPollTime = Time.unscaledTime + Mathf.Clamp(pollIntervalSec, 0.04f, 0.5f);
                string url = pi5BaseUrl + "/api/state";
                CancellationToken token = cts != null ? cts.Token : CancellationToken.None;
                _ = PollOnceAsync(url, token);
            }

            if (hasTargetPose && arm != null && arm.IsConfigured)
            {
                float alpha = 1f - Mathf.Exp(-Mathf.Max(2f, smoothSpeed) * Time.deltaTime);
                currentPose = new JointPose(
                    Mathf.Lerp(currentPose.J1, targetPose.J1, alpha),
                    Mathf.Lerp(currentPose.J2, targetPose.J2, alpha),
                    Mathf.Lerp(currentPose.J3, targetPose.J3, alpha),
                    Mathf.Lerp(currentPose.J4, targetPose.J4, alpha),
                    Mathf.Lerp(currentPose.J5, targetPose.J5, alpha),
                    Mathf.Lerp(currentPose.J6, targetPose.J6, alpha)
                );
                arm.ApplyPose(currentPose);
            }
        }

        private async Task PollOnceAsync(string url, CancellationToken token)
        {
            try
            {
                if (http == null) return;
                using HttpResponseMessage resp = await http.GetAsync(url, token).ConfigureAwait(false);
                if (!resp.IsSuccessStatusCode)
                {
                    MarkOffline($"Pi 5 HTTP {(int)resp.StatusCode}");
                    return;
                }
                string json = await resp.Content.ReadAsStringAsync().ConfigureAwait(false);
                Pi5StateDto dto = JsonUtility.FromJson<Pi5StateDto>(json);
                if (dto == null || dto.angles == null || dto.angles.Length < 6)
                {
                    MarkOffline("Pi 5 dữ liệu JSON thiếu angles");
                    return;
                }

                mainQueue.Enqueue(() =>
                {
                    if (!SyncEnabled) return;
                    bool wasConn = IsConnected;
                    IsConnected = true;
                    LastRawServoAngles = dto.angles;
                    LastFps = dto.fps;
                    LastStm32Ok = dto.stm32_connected;
                    LastNote = dto.note ?? "";
                    int go = dto.calib != null ? dto.calib.grip_open : 121;
                    int gc = dto.calib != null ? dto.calib.grip_close : 40;
                    targetPose = RealServoToUnityPose(dto.angles, go, gc);
                    hasTargetPose = true;
                    StatusSummary = $"Pi 5 LIVE ({dto.fps:F0} FPS | {(dto.stm32_connected ? "STM32 OK" : "SIM")})";
                    if (!wasConn) OnSyncStatusChanged?.Invoke(true, StatusSummary);
                });
            }
            catch (OperationCanceledException)
            {
            }
            catch (Exception ex)
            {
                MarkOffline($"Không kết nối được {pi5BaseUrl} ({ex.GetType().Name})");
            }
            finally
            {
                Interlocked.Exchange(ref inFlight, 0);
            }
        }

        private void MarkOffline(string reason)
        {
            mainQueue.Enqueue(() =>
            {
                bool wasConn = IsConnected;
                IsConnected = false;
                StatusSummary = reason;
                if (wasConn) OnSyncStatusChanged?.Invoke(false, StatusSummary);
            });
        }
    }
}
