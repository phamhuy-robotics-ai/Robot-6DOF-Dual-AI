using UnityEngine;

namespace HuyRobotics.Sim
{
    public sealed class RobotArm6DOF : MonoBehaviour
    {
        // Exact 4-bar parallelogram gripper linkage geometry (matching Photos 1-6 of user's real gripper!)
        public const float GearPivotX = 0.0138f;
        public const float GearPivotZ = 0.0250f;
        public const float BarPivotX = 0.0058f;
        public const float BarPivotZ = 0.0420f;
        public const float LinkArmLength = 0.0300f;

        [SerializeField] private Transform[] joints;
        [SerializeField] private Transform tcp, leftJaw, rightJaw, wristCameraMount;
        [SerializeField] private Transform leftGear, rightGear, leftLinkBar, rightLinkBar;
        private BlockEntity held;

        public Transform Tcp => tcp;
        public Transform WristCameraMount => wristCameraMount;
        public BlockEntity HeldBlock => held;
        public JointPose Pose { get; private set; } = RobotConfig.Home;
        public bool IsConfigured => joints != null && joints.Length == 5 &&
                                    System.Array.TrueForAll(joints, joint => joint != null) &&
                                    tcp != null && leftJaw != null && rightJaw != null && wristCameraMount != null;

        public void Configure(Transform[] axes, Transform tool, Transform left, Transform right, Transform cameraMount,
                              Transform gearL = null, Transform gearR = null,
                              Transform barL = null, Transform barR = null)
        {
            joints = axes;
            tcp = tool;
            leftJaw = left;
            rightJaw = right;
            wristCameraMount = cameraMount;
            leftGear = gearL;
            rightGear = gearR;
            leftLinkBar = barL;
            rightLinkBar = barR;
            ApplyPose(RobotConfig.Home);
        }

        private void Awake()
        {
            if (IsConfigured) ApplyPose(RobotConfig.Home);
        }

        public void ApplyProtocol(STM32ProtocolEmulator protocol)
        {
            var before = Pose;
            float Angle(int i) => protocol.PwmEnabled(i)
                ? Mathf.Clamp(RobotConfig.ServoToJoint(i, protocol.CurrentAngle(i)), RobotConfig.Joints[i].Min, RobotConfig.Joints[i].Max)
                : before[i];
            ApplyPose(new JointPose(Angle(0), Angle(1), Angle(2), Angle(3), Angle(4), Angle(5)));
        }

        public void ApplyPose(JointPose pose)
        {
            Pose = pose;
            joints[0].localRotation = Quaternion.Euler(0, pose.J1, 0);               // J1: Base Yaw
            joints[1].localRotation = Quaternion.Euler(-pose.J2, 0, 0);              // J2: Shoulder Pitch
            joints[2].localRotation = Quaternion.Euler(-pose.J3, 0, 0);              // J3: Elbow Pitch
            joints[3].localRotation = Quaternion.AngleAxis(pose.J4, Vector3.forward);// J4: Forearm Roll (xoay ngang)
            joints[4].localRotation = Quaternion.Euler(-pose.J5, 0, 0);              // J5: Wrist Pitch (gập lên/xuống)
            UpdateJaws();
        }

        private void UpdateJaws()
        {
            float openT = Mathf.InverseLerp(RobotConfig.ClosedGripper, RobotConfig.OpenGripper, Pose.J6);
            // Parallelogram sweep angle theta: 3 deg (closed, Photo 4) -> 68 deg (6.0 cm wide open, Photos 1 & 2!)
            float thetaDeg = Mathf.Lerp(3f, 68f, openT);
            if (held != null)
            {
                float halfWidth = held.Size.x * 0.5f + Mathf.Abs(held.transform.localPosition.x) + 0.002f;
                float reqPx = halfWidth + 0.003f;
                float sinReq = Mathf.Clamp((reqPx - BarPivotX) / LinkArmLength, 0.05f, 0.94f);
                thetaDeg = Mathf.Max(thetaDeg, Mathf.Asin(sinReq) * Mathf.Rad2Deg);
            }

            float rad = thetaDeg * Mathf.Deg2Rad;
            float px = BarPivotX + LinkArmLength * Mathf.Sin(rad);
            float pz = BarPivotZ + LinkArmLength * Mathf.Cos(rad);

            // Both jaws stay strictly parallel while tracking the exact 4-bar parallelogram pivot tip!
            leftJaw.localPosition = new Vector3(-px, 0f, pz - RobotConfig.L5);
            rightJaw.localPosition = new Vector3(px, 0f, pz - RobotConfig.L5);

            // Counter-rotate the two white 24-tooth spur gears AND the two black inner parallel linkage bars in exact lockstep!
            if (leftGear != null) leftGear.localRotation = Quaternion.Euler(0, -thetaDeg, 0);
            if (rightGear != null) rightGear.localRotation = Quaternion.Euler(0, thetaDeg, 0);
            if (leftLinkBar != null) leftLinkBar.localRotation = Quaternion.Euler(0, -thetaDeg, 0);
            if (rightLinkBar != null) rightLinkBar.localRotation = Quaternion.Euler(0, thetaDeg, 0);
        }

        public bool TryGrip(BlockEntity block)
        {
            if (block == null || !block.isActiveAndEnabled || held != null || block.IsHeld ||
                Pose.J6 > RobotConfig.ClosedGripper + 1 || Vector3.Dot(tcp.forward, Vector3.down) < 0.995f)
                return false;

            Vector3 local = tcp.InverseTransformPoint(block.transform.position);
            if (Mathf.Abs(local.x) > 0.008f || Mathf.Abs(local.y) > 0.008f ||
                Mathf.Abs(local.z) > 0.014f || Mathf.Abs(local.x) + block.Size.x / 2f > RobotConfig.MaxGripperOpening * 0.5f + 0.003f)
                return false;

            held = block;
            held.Hold(tcp);
            UpdateJaws();
            return true;
        }

        public bool ReleaseGrip(Transform blocksRoot)
        {
            if (held == null) return false;
            BlockEntity block = held;
            held = null;
            block.Release(blocksRoot);
            UpdateJaws();
            return true;
        }
    }
}
