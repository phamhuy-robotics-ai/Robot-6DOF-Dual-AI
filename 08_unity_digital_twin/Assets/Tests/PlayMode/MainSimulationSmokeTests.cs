using System.Collections;
using System.Collections.Generic;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.TestTools;

namespace HuyRobotics.Sim.Tests
{
    public sealed class MainSimulationSmokeTests
    {
        private PickPlaceStateMachine machine;

        [UnitySetUp]
        public IEnumerator LoadScene()
        {
            yield return SceneManager.LoadSceneAsync("MainSimulation", LoadSceneMode.Single);
            yield return null;
            machine = Object.FindFirstObjectByType<PickPlaceStateMachine>();
            Assert.That(machine, Is.Not.Null);
            Assert.That(machine.State, Is.EqualTo(PickPlaceState.AwaitingArm));
            Assert.That(machine.GoHome(), Is.EqualTo(CommandResult.Locked));
            Assert.That(machine.ArmSystem(), Is.EqualTo(CommandResult.Accepted));
            Assert.That(machine.ProtocolSnapshot().PwmEnabled(0), Is.False);
            Time.timeScale = 8;
        }

        [TearDown]
        public void ResetTime() => Time.timeScale = 1;

        [UnityTest]
        public IEnumerator ScenePicksRequestedBlockAndPlacesItExactlyOnce()
        {
            var states = new List<PickPlaceState>();
            machine.OnStateChanged += states.Add;
            Assert.That(machine.ExecuteCommand("gap_vat", "vuong", "do"), Is.EqualTo(CommandResult.Accepted));
            Assert.That(machine.StartSortAll(), Is.EqualTo(CommandResult.Busy));
            yield return Until(() => !machine.IsBusy, 25);
            CollectionAssert.AreEqual(new[]
            {
                PickPlaceState.Approach, PickPlaceState.PreGrasp, PickPlaceState.Descend, PickPlaceState.CloseGripper,
                PickPlaceState.Lift, PickPlaceState.MoveToBin, PickPlaceState.Release, PickPlaceState.ReturnHome, PickPlaceState.Idle
            }, states);
            Assert.That(machine.Bins[0].Correct, Is.EqualTo(1));
            Assert.That(machine.Bins[0].Incorrect, Is.Zero);
            Assert.That(machine.Arm.HeldBlock, Is.Null);
            Assert.That(machine.ExecuteCommand("gap_vat", "vuong", "do"), Is.EqualTo(CommandResult.NotFound));
            Assert.That(Vector3.Distance(machine.Arm.Tcp.position, Kinematics6DOF.Forward(RobotConfig.Home)), Is.LessThan(.00001f));
        }

        [UnityTest]
        public IEnumerator SceneSortsPhysicalInventoryAcrossAllFourBins()
        {
            var messages = new List<string>();
            machine.OnLog += messages.Add;
            Assert.That(machine.ExecuteCommand("phan_loai"), Is.EqualTo(CommandResult.Accepted));
            yield return Until(() => !machine.IsBusy, 55);
            CollectionAssert.IsEmpty(messages);
            int[] counts = { 2, 2, 4, 2 };
            for (int i = 0; i < counts.Length; i++)
            {
                Assert.That(machine.Bins[i].Correct, Is.EqualTo(counts[i]), $"bin {i + 1}");
                Assert.That(machine.Bins[i].Incorrect, Is.Zero);
            }
            foreach (BlockEntity block in machine.Spawner.Blocks)
                Assert.That(machine.Spawner.InTray(block.transform.position), Is.False);
        }

        [UnityTest]
        public IEnumerator ResetDuringGripAndStopDuringSortClearOldJobsAndInput()
        {
            string[] first = { "vuong", "do" };
            var observed = new List<string>();
            machine.OnUartReply += observed.Add;
            Assert.That(machine.ExecutePickBlock(first[0], first[1]), Is.EqualTo(CommandResult.Accepted));
            yield return Until(() => machine.Arm.HeldBlock != null, 15);
            BlockEntity original = machine.Arm.HeldBlock;
            machine.Spawner.ResetTray(25);
            Assert.That(machine.Arm.HeldBlock, Is.Null);
            Assert.That(original.gameObject.activeSelf, Is.False);
            Assert.That(machine.IsBusy, Is.False);
            Assert.That(machine.Spawner.Blocks.Count, Is.EqualTo(10));
            VerifySeedLayout();
            var positions = new List<Vector3>();
            foreach (BlockEntity block in machine.Spawner.Blocks) positions.Add(block.transform.position);
            machine.Spawner.ResetTray(25);
            for (int i = 0; i < positions.Count; i++)
                Assert.That(machine.Spawner.Blocks[i].transform.position, Is.EqualTo(positions[i]));

            Assert.That(machine.StartSortAll(), Is.EqualTo(CommandResult.Accepted));
            yield return Until(() => machine.Arm.HeldBlock != null, 15);
            Assert.That(machine.ExecuteCommand("dung_lai"), Is.EqualTo(CommandResult.Accepted));
            Assert.That(machine.Arm.HeldBlock, Is.Null);
            Assert.That(machine.IsBusy, Is.False);
            Assert.That(machine.State, Is.EqualTo(PickPlaceState.EmergencyStopped));
            Vector3 frozen = machine.Arm.Tcp.position;
            Assert.That(machine.ProtocolSnapshot().PwmEnabled(0), Is.False);
            Assert.That(machine.ArmSystem(), Is.EqualTo(CommandResult.InvalidTransition));
            Assert.That(machine.ReleaseEStop(), Is.EqualTo(CommandResult.Accepted));
            Assert.That(machine.ExecuteCommand("ve_goc"), Is.EqualTo(CommandResult.Locked));
            Assert.That(machine.SubmitUart(System.Text.Encoding.ASCII.GetBytes("ALL 90 90 90 90 90 90\n")), Is.EqualTo(CommandResult.Accepted));
            Assert.That(machine.ArmSystem(), Is.EqualTo(CommandResult.Accepted));
            yield return new WaitForSeconds(.5f);
            Assert.That(machine.ProtocolSnapshot().PwmEnabled(0), Is.False);
            Assert.That(machine.Arm.Tcp.position, Is.EqualTo(frozen));
            CollectionAssert.IsEmpty(observed);
            Assert.That(machine.ExecuteCommand("ve_goc"), Is.EqualTo(CommandResult.Accepted));
            yield return Until(() => !machine.IsBusy, 20);
            Assert.That(machine.ProtocolSnapshot().PwmEnabled(0), Is.True);
            Assert.That(Vector3.Distance(machine.Arm.Tcp.position, Kinematics6DOF.Forward(RobotConfig.Home)), Is.LessThan(.00001f));
        }

        [UnityTest]
        public IEnumerator SensorCountsWrongBlockOnceAcrossMultipleCollidersAndReentry()
        {
            BlockEntity block = machine.Spawner.Blocks[0];
            SortingBinSensor wrongBin = machine.Bins[1];
            var child = new GameObject("Secondary collider");
            child.transform.SetParent(block.transform, false);
            child.AddComponent<BoxCollider>().size = Vector3.one * .4f;
            Vector3 home = block.transform.position;
            Vector3 slot = new Vector3(wrongBin.transform.position.x, RobotConfig.BinFloor + block.Size.y / 2 + .003f,
                wrongBin.transform.position.z);
            Place(slot);
            yield return Until(() => wrongBin.Incorrect == 1, 10);
            Place(home);
            yield return new WaitForSeconds(.14f);
            Place(slot);
            yield return new WaitForSeconds(.26f);
            Assert.That(wrongBin.Incorrect, Is.EqualTo(1));
            Assert.That(wrongBin.Correct, Is.Zero);
            machine.Spawner.ResetTray();
            Assert.That(wrongBin.Incorrect, Is.Zero);

            void Place(Vector3 point)
            {
                block.Body.position = point;
                block.Body.linearVelocity = Vector3.zero;
                block.Body.WakeUp();
            }
        }

        private void VerifySeedLayout()
        {
            var identities = new HashSet<(BlockShape, BlockColor)>();
            var points = new List<Bounds>();
            foreach (BlockEntity block in machine.Spawner.Blocks)
            {
                Assert.That(machine.Spawner.InTray(block.transform.position), Is.True);
                Assert.That(RobotConfig.Radius(block.transform.position), Is.InRange(RobotConfig.RMin, RobotConfig.RMax));
                Assert.That(identities.Add((block.Shape, block.Color)), Is.True);
                var volume = new Bounds(block.transform.position, block.Size);
                foreach (Bounds other in points) Assert.That(volume.Intersects(other), Is.False);
                points.Add(volume);
            }
            Assert.That(identities.SetEquals(BlockSpawner.Inventory), Is.True);
        }

        private static IEnumerator Until(System.Func<bool> condition, float timeout)
        {
            float end = Time.realtimeSinceStartup + timeout;
            while (!condition() && Time.realtimeSinceStartup < end)
                yield return null;
            Assert.That(condition(), Is.True, "Simulation did not finish before the real-time timeout.");
        }
    }
}
