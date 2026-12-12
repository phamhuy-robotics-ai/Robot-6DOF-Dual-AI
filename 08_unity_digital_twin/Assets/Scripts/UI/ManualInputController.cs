using System;
using System.Text;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;

namespace HuyRobotics.Sim
{
    /// <summary>
    /// Manual keyboard (A/D, W/S, Q/E, R/F, Z/C, Space, H, Esc) and optional Gamepad/PS2 input controller.
    /// Strictly silent when idle so automated tests and boot-interlock state are never disturbed.
    /// </summary>
    public sealed class ManualInputController : MonoBehaviour
    {
        [SerializeField] private PickPlaceStateMachine machine;
        [SerializeField] private RobotSpeechFeedback speechFeedback;
        [SerializeField] private float keyRepeatIntervalSec = 0.08f;
        [SerializeField] private int jointStepDeg = 4;

        private float nextKeyTickTime;
        private bool gripperClosedToggle;
        private bool ps2ActiveLastFrame;

        public void Configure(PickPlaceStateMachine stateMachine, RobotSpeechFeedback feedback)
        {
            machine = stateMachine;
            speechFeedback = feedback;
        }

        private void Awake()
        {
            if (machine == null) machine = FindFirstObjectByType<PickPlaceStateMachine>();
            if (speechFeedback == null) speechFeedback = FindFirstObjectByType<RobotSpeechFeedback>();
        }

        private void Update()
        {
            if (machine == null || !machine.IsConfigured) return;

            // Escape ALWAYS triggers E-STOP even while focused on an InputField
            if (Input.GetKeyDown(KeyCode.Escape))
            {
                if (machine.TriggerEStop() == CommandResult.Accepted)
                    speechFeedback?.SpeakEStop("Đã kích hoạt DỪNG KHẨN CẤP bằng phím Esc.");
                return;
            }

            if (IsTypingInUiField()) return;

            // H: Return Home
            if (Input.GetKeyDown(KeyCode.H))
            {
                CommandResult res = machine.GoHome();
                if (res == CommandResult.Accepted) speechFeedback?.SpeakConfirm("Đang đưa cánh tay về HOME.");
                else if (res == CommandResult.Locked) speechFeedback?.SpeakWarning("Cần ARM hệ thống trước khi về HOME.");
                return;
            }

            // Space: Toggle J6 Gripper Open/Close
            if (Input.GetKeyDown(KeyCode.Space))
            {
                if (machine.Safety == SafetyState.Armed && !machine.IsBusy)
                {
                    gripperClosedToggle = !gripperClosedToggle;
                    int[] raw = ReadCurrentServoAngles();
                    raw[5] = RobotConfig.JointToServo(5, gripperClosedToggle ? RobotConfig.ClosedGripper : RobotConfig.OpenGripper);
                    if (!gripperClosedToggle && machine.Arm != null && machine.Spawner != null)
                        machine.Arm.ReleaseGrip(machine.Spawner.BlocksRoot);
                    SendAllUart(raw);
                }
                return;
            }

            // Continuous joint step hotkeys
            if (Time.unscaledTime >= nextKeyTickTime && machine.Safety == SafetyState.Armed && !machine.IsBusy)
            {
                int d0 = (Input.GetKey(KeyCode.D) ? 1 : 0) - (Input.GetKey(KeyCode.A) ? 1 : 0);
                int d1 = (Input.GetKey(KeyCode.W) ? 1 : 0) - (Input.GetKey(KeyCode.S) ? 1 : 0);
                int d2 = (Input.GetKey(KeyCode.Q) ? 1 : 0) - (Input.GetKey(KeyCode.E) ? 1 : 0);
                int d3 = (Input.GetKey(KeyCode.R) ? 1 : 0) - (Input.GetKey(KeyCode.F) ? 1 : 0);
                int d4 = (Input.GetKey(KeyCode.C) ? 1 : 0) - (Input.GetKey(KeyCode.Z) ? 1 : 0);

                if (d0 != 0 || d1 != 0 || d2 != 0 || d3 != 0 || d4 != 0)
                {
                    nextKeyTickTime = Time.unscaledTime + keyRepeatIntervalSec;
                    int[] raw = ReadCurrentServoAngles();
                    raw[0] = Mathf.Clamp(raw[0] + d0 * jointStepDeg, 0, 180);
                    raw[1] = Mathf.Clamp(raw[1] + d1 * jointStepDeg, 0, 180);
                    raw[2] = Mathf.Clamp(raw[2] + d2 * jointStepDeg, 0, 180);
                    raw[3] = Mathf.Clamp(raw[3] + d3 * jointStepDeg, 0, 180);
                    raw[4] = Mathf.Clamp(raw[4] + d4 * jointStepDeg, 0, 180);
                    SendAllUart(raw);
                }
            }

            PollOptionalGamepad();
        }

        private void PollOptionalGamepad()
        {
            if (machine.IsBusy) return;
            string[] sticks = Input.GetJoystickNames();
            bool hasStick = false;
            for (int i = 0; i < sticks.Length; i++)
            {
                if (!string.IsNullOrWhiteSpace(sticks[i])) { hasStick = true; break; }
            }
            if (!hasStick) return;

            bool startPressed = Input.GetKey(KeyCode.JoystickButton7);
            bool selectPressed = Input.GetKey(KeyCode.JoystickButton6);
            bool r1Pressed = Input.GetKey(KeyCode.JoystickButton5);
            bool r2Pressed = Input.GetKey(KeyCode.JoystickButton4);

            float hx = SafeAxis("Horizontal");
            float vy = SafeAxis("Vertical");

            bool anyInput = startPressed || selectPressed || r1Pressed || r2Pressed ||
                            Mathf.Abs(hx) > 0.2f || Mathf.Abs(vy) > 0.2f;
            if (!anyInput && !ps2ActiveLastFrame) return;

            ps2ActiveLastFrame = anyInput;
            ushort buttons = 0;
            if (startPressed) buttons |= STM32ProtocolEmulator.Start;
            if (selectPressed) buttons |= STM32ProtocolEmulator.Select;
            if (r1Pressed) buttons |= STM32ProtocolEmulator.R1;
            if (r2Pressed) buttons |= STM32ProtocolEmulator.R2;

            byte lx = (byte)Mathf.Clamp(Mathf.RoundToInt(128f + hx * 127f), 0, 255);
            byte ly = (byte)Mathf.Clamp(Mathf.RoundToInt(128f - vy * 127f), 0, 255);
            machine.SubmitPs2(new Ps2Frame(true, buttons, lx, ly, 128, 128));
        }

        private static float SafeAxis(string name)
        {
            try { return Input.GetAxisRaw(name); }
            catch { return 0f; }
        }

        private static bool IsTypingInUiField()
        {
            if (EventSystem.current == null) return false;
            GameObject selected = EventSystem.current.currentSelectedGameObject;
            if (selected == null) return false;
            return selected.GetComponent<InputField>() != null;
        }

        private int[] ReadCurrentServoAngles()
        {
            Stm32Snapshot snap = machine.ProtocolSnapshot();
            var raw = new int[6];
            for (int i = 0; i < 6; i++)
                raw[i] = snap.PwmEnabled(i) ? snap.Current[i] : RobotConfig.JointToServo(i, machine.Arm.Pose[i]);
            return raw;
        }

        private void SendAllUart(int[] raw)
        {
            string line = FormattableString.Invariant(
                $"ALL {raw[0]} {raw[1]} {raw[2]} {raw[3]} {raw[4]} {raw[5]}\n");
            machine.SubmitUart(Encoding.ASCII.GetBytes(line));
        }
    }
}
