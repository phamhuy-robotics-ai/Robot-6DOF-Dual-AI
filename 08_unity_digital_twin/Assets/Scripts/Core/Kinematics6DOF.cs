using UnityEngine;

namespace HuyRobotics.Sim
{
    public enum IkFailure { None, InvalidInput, SingularYaw, OutsideAnnulus, WristUnreachable, SingularElbow, JointLimits }

    public static class Kinematics6DOF
    {
        // Exact Fabri Creator Brazo 4.0 kinematic chain: J1(Yaw Y) -> J2(Pitch -X) -> J3(Pitch -X) -> J4(Roll +Z) -> J5(Pitch -X).
        public static Quaternion ToolRotation(JointPose pose)
        {
            return Quaternion.Euler(0, pose.J1, 0) *
                   Quaternion.Euler(-(pose.J2 + pose.J3), 0, 0) *
                   Quaternion.AngleAxis(pose.J4, Vector3.forward) *
                   Quaternion.Euler(-pose.J5, 0, 0);
        }

        public static Vector3 Forward(JointPose pose)
        {
            Quaternion q1 = Quaternion.Euler(0, pose.J1, 0);
            Quaternion q2 = q1 * Quaternion.Euler(-pose.J2, 0, 0);
            Quaternion q3 = q2 * Quaternion.Euler(-pose.J3, 0, 0);
            Quaternion q5 = q3 * Quaternion.AngleAxis(pose.J4, Vector3.forward) * Quaternion.Euler(-pose.J5, 0, 0);
            Vector3 p = RobotConfig.BaseWorld + new Vector3(0, RobotConfig.L1, 0);
            p += q2 * new Vector3(0, 0, RobotConfig.L2);
            p += q3 * new Vector3(0, 0, RobotConfig.L3);
            p += q5 * new Vector3(0, 0, RobotConfig.L4 + RobotConfig.L5);
            return p;
        }

        public static IkFailure SolveDown(Vector3 world, float roll, float gripper, out JointPose result) =>
            Solve(world, -90f, roll, gripper, out result);

        // Pitch is relative to the radial horizontal plane; roll is J4 forearm roll limit-checked (kept planar 0 when J5 pitches vertically).
        public static IkFailure Solve(Vector3 world, float pitch, float roll, float gripper, out JointPose result)
        {
            result = default;
            if (!float.IsFinite(world.x) || !float.IsFinite(world.y) || !float.IsFinite(world.z) ||
                !float.IsFinite(pitch) || !float.IsFinite(roll) || !float.IsFinite(gripper))
                return IkFailure.InvalidInput;

            Vector3 offset = world - RobotConfig.BaseWorld;
            float r = RobotConfig.Radius(world);
            if (r < 0.000001f) return IkFailure.SingularYaw;
            if (r < RobotConfig.RMin - 0.000001f || r > RobotConfig.RMax + 0.000001f)
                return IkFailure.OutsideAnnulus;

            pitch = Mathf.DeltaAngle(0, pitch);
            roll = Mathf.DeltaAngle(0, roll);
            if (!RobotConfig.Joints[3].Contains(roll)) return IkFailure.JointLimits;

            float tool = RobotConfig.L4 + RobotConfig.L5;
            float radial = r - tool * Mathf.Cos(pitch * Mathf.Deg2Rad);
            float rise = offset.y - RobotConfig.L1 - tool * Mathf.Sin(pitch * Mathf.Deg2Rad);
            float a = RobotConfig.L2, b = RobotConfig.L3;
            float cosine = (radial * radial + rise * rise - a * a - b * b) / (2 * a * b);
            if (cosine < -1.000001f || cosine > 1.000001f) return IkFailure.WristUnreachable;
            if (Mathf.Abs(cosine) >= 0.999999f) return IkFailure.SingularElbow;

            float yaw = Mathf.Atan2(offset.x, offset.z) * Mathf.Rad2Deg;
            float elbow = Mathf.Acos(cosine);
            if (TryBranch(yaw, radial, rise, -elbow, pitch, roll, gripper, out result) ||
                TryBranch(yaw, radial, rise, elbow, pitch, roll, gripper, out result))
                return IkFailure.None;
            return IkFailure.JointLimits;
        }

        private static bool TryBranch(float yaw, float radial, float rise, float elbow,
            float pitch, float roll, float gripper, out JointPose result)
        {
            float shoulder = Mathf.Atan2(rise, radial) -
                             Mathf.Atan2(RobotConfig.L3 * Mathf.Sin(elbow), RobotConfig.L2 + RobotConfig.L3 * Mathf.Cos(elbow));
            shoulder *= Mathf.Rad2Deg;
            elbow *= Mathf.Rad2Deg;
            float wristPitch = Mathf.DeltaAngle(0, pitch - shoulder - elbow);
            // Because J4 (Forearm Roll) sits before J5 (Wrist Pitch) on Fabri Creator Brazo 4.0,
            // keep J4=0 whenever J5 is pitched so the wrist bends strictly in the radial vertical plane.
            float j4Roll = Mathf.Abs(wristPitch) < 0.5f ? roll : 0f;
            var pose = new JointPose(yaw, shoulder, elbow, j4Roll, wristPitch, gripper);
            result = RobotConfig.WithinLimits(pose) ? pose : default;
            return RobotConfig.WithinLimits(pose);
        }
    }
}
