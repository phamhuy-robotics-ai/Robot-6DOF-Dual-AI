using System;
using System.Collections.Generic;
using UnityEngine;

namespace HuyRobotics.Sim
{
    public enum BlockShape { Vuong = 1, TamGiac = 2, ChuNhat = 3, TruTron = 4 }
    public enum BlockColor { Do, Vang, XanhLa, XanhDuong, Trang }

    public readonly struct JointLimit
    {
        public readonly int Channel;
        public readonly float Min, Max, AtServoZero;

        public JointLimit(int channel, float min, float max, float atServoZero)
        {
            Channel = channel;
            Min = min;
            Max = max;
            AtServoZero = atServoZero;
        }

        public bool Contains(float angle) => angle >= Min - 0.001f && angle <= Max + 0.001f;
    }

    public readonly struct JointPose
    {
        public readonly float J1, J2, J3, J4, J5, J6;
        public JointPose(float j1, float j2, float j3, float j4, float j5, float j6)
        {
            J1 = j1;
            J2 = j2;
            J3 = j3;
            J4 = j4;
            J5 = j5;
            J6 = j6;
        }

        public float this[int index] => index switch
        {
            0 => J1, 1 => J2, 2 => J3, 3 => J4, 4 => J5, 5 => J6,
            _ => throw new ArgumentOutOfRangeException(nameof(index))
        };

        public JointPose WithGripper(float angle) => new JointPose(J1, J2, J3, J4, J5, angle);
    }

    public static class RobotConfig
    {
        public const float Cm = 0.01f;

        // Real physical workspace measurements (60x60 cm wooden board, Ø18 cm base, 26x20 cm wooden tray, Ø10 cm circles)
        public const float TableSize = 0.60f, BinSize = 0.10f;
        public const float TrayWidth = 0.26f, TrayDepth = 0.20f;
        public const float RMin = 0.10f, RMax = 0.30f;
        public const float TrayFloor = 0.003f, BinFloor = 0.001f;
        public const float BaseDiameter = 0.18f;

        // Real physical 6-DOF Fabri Creator Brazo 4.0 link lengths (in metres):
        // L1 = 15 cm (wood -> shoulder J2), L2 = 16 cm (shoulder -> elbow J3),
        // L3 = 11 cm (elbow -> wrist pitch J5, with forearm roll J4 at 7.6 cm), L4 + L5 = 12 cm (wrist pitch J5 -> gripper TCP).
        public const float L1 = 0.150f, L2 = 0.160f, L3 = 0.110f, L4 = 0.032f, L5 = 0.088f;
        public const float OpenGripper = 155f, ClosedGripper = 40f;
        public const float MaxGripperOpening = 0.060f; // Real gripper opens up to 6.0 cm

        public static readonly Vector2 BaseCm = new Vector2(30f, 22.5f);
        public static readonly Vector2 TrayCm = new Vector2(30f, 46.0f);
        public static IReadOnlyList<Vector2> MarkersCm { get; } = Array.AsReadOnly(new[]
        {
            new Vector2(20.5f, 48.5f), new Vector2(39.5f, 48.5f),
            new Vector2(20.5f, 39.0f), new Vector2(39.5f, 39.0f)
        });

        // 4 Hiwonder-style circular sorting zones (Ø10 cm) — IK-verified straight-down for L1=15,L2=16,L3=11,L4+L5=12 cm
        public static IReadOnlyList<Vector2> BinCentersCm { get; } = Array.AsReadOnly(new[]
        {
            new Vector2(10.5f, 36.0f), new Vector2(10.5f, 25.0f),
            new Vector2(49.5f, 36.0f), new Vector2(49.5f, 25.0f)
        });

        // Fabri Creator Brazo 4.0 true joint order (Y-P-P-R-P):
        // J1 yaw around +Y; J2-J3 pitch around local -X;
        // J4 forearm roll (xoay ngang) around local +Z; J5 wrist pitch (gập lên/xuống) around local -X; J6 gripper gap.
        public static IReadOnlyList<JointLimit> Joints { get; } = Array.AsReadOnly(new[]
        {
            new JointLimit(0, -90, 90, -90), new JointLimit(1, -10, 170, -10),
            new JointLimit(2, -165, 15, -165), new JointLimit(5, -90, 90, -90),
            new JointLimit(10, -150, 30, -150), new JointLimit(15, 20, 160, 0)
        });

        // Lower-left drawing origin, with the drawing upright as viewed from above.
        public static Vector3 DrawingToWorld(Vector2 xyCm, float heightMetres = 0) =>
            new Vector3(xyCm.x * Cm, heightMetres, xyCm.y * Cm);

        public static Vector2 WorldToDrawing(Vector3 xyzMetres) =>
            new Vector2(xyzMetres.x / Cm, xyzMetres.z / Cm);

        public static Vector3 BaseWorld => DrawingToWorld(BaseCm);
        public static float Radius(Vector3 world)
        {
            Vector3 offset = world - BaseWorld;
            return new Vector2(offset.x, offset.z).magnitude;
        }

        public static float ServoToJoint(int index, float raw) => raw + Joints[index].AtServoZero;
        public static int JointToServo(int index, float degrees) =>
            Mathf.Clamp(Mathf.RoundToInt(degrees - Joints[index].AtServoZero), 0, 180);

        public static JointPose Home { get; } = new JointPose(0, 80, -75, 0, -60, 90);

        public static bool WithinLimits(JointPose pose)
        {
            for (int i = 0; i < Joints.Count; i++)
                if (!Joints[i].Contains(pose[i])) return false;
            return true;
        }

        public static string ShapeId(BlockShape shape) => shape switch
        {
            BlockShape.Vuong => "vuong", BlockShape.TamGiac => "tam_giac",
            BlockShape.ChuNhat => "chu_nhat", BlockShape.TruTron => "tru_tron",
            _ => throw new ArgumentOutOfRangeException(nameof(shape))
        };

        public static string ColorId(BlockColor color) => color switch
        {
            BlockColor.Do => "do", BlockColor.Vang => "vang", BlockColor.XanhLa => "xanh_la",
            BlockColor.XanhDuong => "xanh_duong", BlockColor.Trang => "trang",
            _ => throw new ArgumentOutOfRangeException(nameof(color))
        };
    }
}
