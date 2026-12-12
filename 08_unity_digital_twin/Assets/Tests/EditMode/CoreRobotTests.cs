using System;
using System.Collections.Generic;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

namespace HuyRobotics.Sim.Tests
{
    public sealed class CoreRobotTests
    {
        [Test]
        public void FiveDrawingCentresSolveInDownPose()
        {
            var points = new List<Vector2>(RobotConfig.BinCentersCm) { RobotConfig.TrayCm };
            float max = 0;
            foreach (Vector2 point in points)
            {
                foreach (float height in new[] { .011f, .090f })
                {
                    Vector3 world = RobotConfig.DrawingToWorld(point, height);
                    Assert.That(Kinematics6DOF.SolveDown(world, 0, 90, out JointPose pose), Is.EqualTo(IkFailure.None), $"{point} at {height}");
                    Assert.That(RobotConfig.WithinLimits(pose), Is.True);
                    Assert.That(Vector3.Dot(Kinematics6DOF.ToolRotation(pose) * Vector3.forward, Vector3.down), Is.GreaterThan(.99999f));
                    max = Mathf.Max(max, Vector3.Distance(Kinematics6DOF.Forward(pose), world));
                    Debug.Log($"Centre {point} cm, R={RobotConfig.Radius(world) * 100:F3} cm, height={height:F3} m");
                }
            }
            Assert.That(max, Is.LessThan(.002f));
            Debug.Log($"Five centres: continuous max TCP error = {max * 1000:F6} mm (10 poses)");
        }

        [Test]
        public void SampleWholeTableAndReportReachabilitySeparatelyFromNumericalError()
        {
            var counts = new int[Enum.GetValues(typeof(IkFailure)).Length];
            int points = 0, unsolvedPoints = 0, sampled = 0;
            float max = 0, quantizedMax = 0;
            foreach (float x in Grid())
            foreach (float z in Grid())
            {
                points++;
                bool any = false;
                foreach (float height in new[] { .011f, .050f, .090f, .160f })
                {
                    Vector3 point = RobotConfig.DrawingToWorld(new Vector2(x, z), height);
                    IkFailure result = Kinematics6DOF.SolveDown(point, 0, 90, out JointPose pose);
                    counts[(int)result]++;
                    sampled++;
                    if (result != IkFailure.None) continue;
                    any = true;
                    Assert.That(RobotConfig.WithinLimits(pose), Is.True);
                    max = Mathf.Max(max, Vector3.Distance(Kinematics6DOF.Forward(pose), point));
                    var q = new float[6];
                    for (int i = 0; i < q.Length; i++) q[i] = RobotConfig.ServoToJoint(i, RobotConfig.JointToServo(i, pose[i]));
                    var quantized = new JointPose(q[0], q[1], q[2], q[3], q[4], q[5]);
                    quantizedMax = Mathf.Max(quantizedMax, Vector3.Distance(Kinematics6DOF.Forward(quantized), point));
                }
                if (!any) unsolvedPoints++;
            }

            Assert.That(counts[0], Is.GreaterThan(800));
            Assert.That(max, Is.LessThan(.002f));
            string tally = string.Join(", ", Array.ConvertAll((IkFailure[])Enum.GetValues(typeof(IkFailure)),
                e => $"{e}={counts[(int)e]}"));
            Debug.Log($"Table sampling (2 cm grid, 4 heights): xy={points}; xy without any solution={unsolvedPoints}; " +
                      $"poses={sampled}; {tally}; max continuous TCP={max * 1000:F6} mm; max integer-servo TCP={quantizedMax * 1000:F6} mm");
        }

        [Test]
        public void HandlesLimitsAnnulusTransformsAndSingularities()
        {
            Vector3 basePoint = RobotConfig.BaseWorld;
            Vector3 Point(float radius, float height) => basePoint + new Vector3(0, height, radius);
            Assert.That(Kinematics6DOF.SolveDown(basePoint, 0, 90, out _), Is.EqualTo(IkFailure.SingularYaw));
            Assert.That(Kinematics6DOF.SolveDown(Point(RobotConfig.RMin - .0001f, .011f), 0, 90, out _), Is.EqualTo(IkFailure.OutsideAnnulus));
            Assert.That(Kinematics6DOF.SolveDown(Point(RobotConfig.RMax + .0001f, .011f), 0, 90, out _), Is.EqualTo(IkFailure.OutsideAnnulus));
            Assert.That(Kinematics6DOF.SolveDown(Point(RobotConfig.RMin, .017f), 0, 90, out _), Is.EqualTo(IkFailure.None));
            Assert.That(Kinematics6DOF.SolveDown(Point(0.265f, .017f), 0, 90, out _), Is.EqualTo(IkFailure.None));
            Assert.That(Kinematics6DOF.Solve(Point(RobotConfig.RMax, .017f), -75f, 0, 90, out _), Is.EqualTo(IkFailure.None));
            Assert.That(Kinematics6DOF.SolveDown(Point(.20f, .55f), 0, 90, out _), Is.EqualTo(IkFailure.WristUnreachable));
            Assert.That(Kinematics6DOF.SolveDown(Point(-.20f, .05f), 0, 90, out _), Is.EqualTo(IkFailure.JointLimits));
            Assert.That(Kinematics6DOF.SolveDown(Point(.20f, .05f), 95, 90, out _), Is.EqualTo(IkFailure.JointLimits));
            Assert.That(Kinematics6DOF.SolveDown(Point(.20f, .05f), 0, 161, out _), Is.EqualTo(IkFailure.JointLimits));
            float radial = .24f;
            float h = RobotConfig.L1 - RobotConfig.L4 - RobotConfig.L5 +
                Mathf.Sqrt(Mathf.Pow(RobotConfig.L2 + RobotConfig.L3, 2) - radial * radial);
            Assert.That(Kinematics6DOF.SolveDown(Point(radial, h), 0, 90, out _), Is.EqualTo(IkFailure.SingularElbow));
            Assert.That(Kinematics6DOF.SolveDown(new Vector3(float.NaN, 0, 0), 0, 90, out _), Is.EqualTo(IkFailure.InvalidInput));
            var cm = new Vector2(39.5f, 49.5f);
            Assert.That(Vector2.Distance(cm, RobotConfig.WorldToDrawing(RobotConfig.DrawingToWorld(cm, .09f))), Is.LessThan(.00001f));
            for (int i = 0; i < 6; i++)
                Assert.That(RobotConfig.ServoToJoint(i, 90), Is.EqualTo(RobotConfig.Home[i]));
        }

        [Test]
        public void UartParsesBytesAndAppliesFirmwareTimingAndLimits()
        {
            var link = new STM32ProtocolEmulator();
            Send(link, "STATUS\n", "OK STATUS pca=1 ps2=0 armed=0 spd=180 s1=-1 s2=-1 s3=-1 s4=-1 s5=-1 s6=-1\n");
            Send(link, "PI");
            Send(link, "N\rG\r\n", "OK PONG\n");
            Send(link, "ping\nPING 1\nSPEED 0\nSPEED 181\n7 0\n1 181\n", Repeat("ERR CMD\n", 6));
            Send(link, "ALL 100 20 30 40 50 181\n", "ERR ANGLE\n");
            CollectionAssert.AreEqual(new[] { -1, -1, -1, -1, -1, -1 }, link.Snapshot().Goals);
            Send(link, "1 1 1 1 1 1 1 1 1\nALL 1 2\n", "ERR ARGS\n", "ERR CMD\n");
            Send(link, "SPEED,+6\n1,+17\n2\t90\n", "OK SPEED=6\n", "OK S1=17\n");
            link.AdvanceBy(19);
            Assert.That(link.Snapshot().Current[0], Is.EqualTo(-1));
            link.AdvanceBy(1);
            Assert.That(link.Snapshot().Current[0], Is.EqualTo(17));
            Assert.That(link.Snapshot().PwmTicks(0), Is.EqualTo(141));
            Send(link, "ALL 30 0 20 40 70 180\n", "OK ALL\n");
            link.AdvanceBy(20);
            CollectionAssert.AreEqual(new[] { 23, 0, 20, 40, 70, 180 }, link.Snapshot().Current);
            link.AdvanceBy(40);
            Assert.That(link.Snapshot().Current[0], Is.EqualTo(30));
            Send(link, "1 0\n", "OK S1=0\n");
            link.AdvanceBy(20);
            Assert.That(link.Snapshot().Current[0], Is.EqualTo(24));
            Send(link, "OFF\n", "OK OFF\n");
            Assert.That(link.Snapshot().PwmEnabled(0), Is.False);
        }

        [Test]
        public void UartHandlesLineBudgetOverflowAndReceiveErrors()
        {
            var link = new STM32ProtocolEmulator();
            Send(link, new string(' ', 91) + "PING\n", "OK PONG\n");
            Send(link, new string(' ', 92) + "PING\nPING\n", "OK PONG\n");
            link.ReceiveAscii(new string(' ', 128) + "\nPING\n");
            link.Pump();
            Assert.That(link.TryReadReply(out _), Is.False);
            link.Pump();
            Assert.That(link.TryReadReply(out string response), Is.True);
            Assert.That(response, Is.EqualTo("OK PONG\n"));
            Send(link, "PI");
            link.SignalReceiveError();
            Send(link, "NG\n");
            Send(link, "PING\nPING\n", "OK PONG\n");
            Send(link, new string('a', 256));
            Send(link, "\nPING\n", "OK PONG\n");
            link.Receive(new byte[] { (byte)'P', 0x80, 10, (byte)'P', (byte)'I', (byte)'N', (byte)'G', 10 });
            link.Pump();
            Assert.That(link.TryReadReply(out response), Is.True);
            Assert.That(response, Is.EqualTo("OK PONG\n"));
            Assert.That(link.TryReadReply(out _), Is.False);
        }

        [Test]
        public void HomeUsesStaggerAndWaitsBeforeServicingBufferedCommands()
        {
            var link = new STM32ProtocolEmulator();
            Send(link, "HOME\nSTATUS\n");
            CollectionAssert.AreEqual(new[] { 90, -1, -1, -1, -1, -1 }, link.Snapshot().Current);
            link.AdvanceBy(79);
            Assert.That(link.PwmEnabled(1), Is.False);
            link.AdvanceBy(1);
            Assert.That(link.PwmEnabled(1), Is.True);
            link.AdvanceBy(399);
            Assert.That(link.Snapshot().SoftArming, Is.True);
            Assert.That(link.Snapshot().Ps2Armed, Is.False);
            Assert.That(link.TryReadReply(out _), Is.False);
            link.AdvanceBy(1);
            Assert.That(link.Snapshot().Ps2Armed, Is.True);
            Assert.That(link.TryReadReply(out string first), Is.True);
            Assert.That(first, Is.EqualTo("OK HOME\n"));
            Assert.That(link.TryReadReply(out string second), Is.True);
            Assert.That(second, Is.EqualTo("OK STATUS pca=1 ps2=0 armed=1 spd=180 s1=90 s2=90 s3=90 s4=90 s5=90 s6=90\n"));
        }

        [Test]
        public void Ps2UsesEdgesDeadbandMappingAndClamp()
        {
            var link = new STM32ProtocolEmulator();
            link.SetPs2Frame(new Ps2Frame(true, STM32ProtocolEmulator.Start));
            link.AdvanceBy(20);
            Assert.That(link.PwmEnabled(0), Is.False);
            link.SetPs2Frame(new Ps2Frame(true, 0));
            link.AdvanceBy(20);
            link.SetPs2Frame(new Ps2Frame(true, STM32ProtocolEmulator.Start));
            link.AdvanceBy(500);
            Assert.That(link.Snapshot().Ps2Armed, Is.True);
            Send(link, "ALL 179 5 2 4 180 0\n", "OK ALL\n");
            link.AdvanceBy(20);
            link.SetPs2Frame(new Ps2Frame(true, (ushort)(STM32ProtocolEmulator.Left | STM32ProtocolEmulator.R1),
                lx: 255, ly: 255, rx: 150, ry: 255));
            link.AdvanceBy(20);
            CollectionAssert.AreEqual(new[] { 180, 0, 0, 4, 166, 14 }, link.Snapshot().Current);
            link.SetPs2Frame(default);
            link.AdvanceBy(20);
            Assert.That(link.Snapshot().Ps2Ok, Is.False);
            Assert.That(link.Snapshot().Ps2Armed, Is.True);
            link.SetPs2Frame(new Ps2Frame(true, 0));
            link.AdvanceBy(20);
            link.SetPs2Frame(new Ps2Frame(true, STM32ProtocolEmulator.Select));
            link.AdvanceBy(20);
            Assert.That(link.Snapshot().PwmEnabled(4), Is.False);
            Assert.That(link.Snapshot().Ps2Armed, Is.False);
        }

        [Test]
        public void EStopCancelsSoftArmMotionAndStaleBytesUntilFreshCommand()
        {
            var link = new STM32ProtocolEmulator();
            Send(link, "HOME\n");
            link.ReceiveAscii("ALL 12 34 56 78 90 12\n2 63");
            link.AdvanceBy(80);
            Assert.That(link.PwmEnabled(1), Is.True);
            Assert.That(link.TriggerEStop(), Is.True);
            Assert.That(link.TriggerEStop(), Is.False);
            Assert.That(link.ArmSystem(), Is.False);
            Send(link, "2 84\n", "ERR ESTOP\n");
            Assert.That(link.ReleaseEStop(), Is.True);
            Assert.That(link.ReleaseEStop(), Is.False);
            Send(link, "HOME\n", "ERR ARM\n");
            link.ReceiveAscii("3 91\n");
            Assert.That(link.ArmSystem(), Is.True);
            Assert.That(link.ArmSystem(), Is.False);
            link.AdvanceBy(2000);
            CollectionAssert.AreEqual(new[] { -1, -1, -1, -1, -1, -1 }, link.Snapshot().Goals);
            CollectionAssert.AreEqual(new[] { -1, -1, -1, -1, -1, -1 }, link.Snapshot().Current);
            Send(link, "4 8\n", "OK S4=8\n");
            link.AdvanceBy(20);
            CollectionAssert.AreEqual(new[] { -1, -1, -1, 8, -1, -1 }, link.Snapshot().Current);
            Send(link, "SPEED 3\n4 170\n", "OK SPEED=3\n", "OK S4=170\n");
            link.AdvanceBy(20);
            Assert.That(link.Snapshot().Current[3], Is.EqualTo(11));
            Assert.That(link.TriggerEStop(), Is.True);
            Assert.That(link.Snapshot().PwmEnabled(3), Is.False);
            Assert.That(link.Snapshot().Goals[3], Is.EqualTo(-1));
        }

        [Test]
        public void SavedSceneMatchesDrawingFkAndOfficialTextMeshProRuntime()
        {
            const string path = "Assets/Scenes/MainSimulation.unity";
            var scene = EditorSceneManager.OpenScene(path, OpenSceneMode.Single);
            Assert.That(scene.IsValid(), Is.True);
            var machine = UnityEngine.Object.FindFirstObjectByType<PickPlaceStateMachine>();
            Assert.That(machine.IsConfigured, Is.True);
            Assert.That(GraphicsSettings.currentRenderPipeline, Is.Null);
            Assert.That(typeof(TMPro.TMP_Text).Assembly.GetName().Name, Is.EqualTo("Unity.TextMeshPro"));
            Assert.That(Camera.main, Is.Not.Null);
            for (int i = 0; i < machine.Bins.Count; i++)
            {
                Assert.That(machine.Bins[i].AcceptedShape, Is.EqualTo((BlockShape)(i + 1)));
                Vector2 cm = RobotConfig.WorldToDrawing(machine.Bins[i].transform.position);
                Assert.That(Vector2.Distance(cm, RobotConfig.BinCentersCm[i]), Is.LessThan(.0001f));
                Assert.That(machine.Bins[i].Sensor.isTrigger, Is.True);
            }
            var board = GameObject.Find("Bản vẽ gốc · XY");
            var texture = (Texture2D)board.GetComponent<MeshRenderer>().sharedMaterial.mainTexture;
            Assert.That(texture.width, Is.EqualTo(2048));
            Assert.That(texture.height, Is.EqualTo(2048));
            Vector2[] uv = board.GetComponent<MeshFilter>().sharedMesh.uv;
            Assert.That(uv[0].x, Is.EqualTo(0f).Within(.00001f));
            Assert.That(uv[0].y, Is.EqualTo(0f).Within(.00001f));
            Assert.That(uv[2].x, Is.EqualTo(1f).Within(.00001f));
            Assert.That(uv[2].y, Is.EqualTo(1f).Within(.00001f));
            foreach (Vector2 point in new List<Vector2>(RobotConfig.BinCentersCm) { RobotConfig.TrayCm })
            {
                Assert.That(Kinematics6DOF.SolveDown(RobotConfig.DrawingToWorld(point, .040f), 30, 155, out JointPose pose), Is.EqualTo(IkFailure.None));
                machine.Arm.ApplyPose(pose);
                Assert.That(Vector3.Distance(machine.Arm.Tcp.position, Kinematics6DOF.Forward(pose)), Is.LessThan(.00001f));
                Assert.That(Vector3.Dot(machine.Arm.Tcp.forward, machine.Arm.WristCameraMount.forward), Is.GreaterThan(.99999f));
                Assert.That(Vector3.Dot(machine.Arm.WristCameraMount.forward, Vector3.down), Is.GreaterThan(.99999f));
            }
            machine.Arm.ApplyPose(RobotConfig.Home);
        }

        private static IEnumerable<float> Grid()
        {
            for (int i = 0; i <= 60; i += 2) yield return i;
        }

        private static string[] Repeat(string message, int n)
        {
            var messages = new string[n];
            Array.Fill(messages, message);
            return messages;
        }

        private static void Send(STM32ProtocolEmulator link, string command, params string[] expected)
        {
            link.ReceiveAscii(command);
            link.Pump();
            foreach (string response in expected)
            {
                Assert.That(link.TryReadReply(out string actual), Is.True, command);
                Assert.That(actual, Is.EqualTo(response));
            }
            Assert.That(link.TryReadReply(out string extra), Is.False, extra);
        }
    }
}
