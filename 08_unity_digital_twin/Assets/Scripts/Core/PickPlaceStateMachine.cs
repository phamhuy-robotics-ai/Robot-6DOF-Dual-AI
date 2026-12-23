using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;

namespace HuyRobotics.Sim
{
    public enum PickPlaceState
    {
        Idle, Approach, PreGrasp, Descend, CloseGripper, Lift, MoveToBin, Release, ReturnHome, EmergencyStopped, AwaitingArm
    }

    public enum CommandResult { Accepted, Busy, Locked, Invalid, NotFound, Unreachable, InvalidTransition, NotReady }

    public sealed class PickPlaceStateMachine : MonoBehaviour
    {
        private readonly struct Move
        {
            public readonly PickPlaceState State;
            public readonly JointPose Pose;
            public Move(PickPlaceState state, JointPose pose) { State = state; Pose = pose; }
        }

        [SerializeField] private RobotArm6DOF arm;
        [SerializeField] private BlockSpawner spawner;
        [SerializeField] private SortingBinSensor[] bins;

        private readonly STM32ProtocolEmulator protocol = new STM32ProtocolEmulator(initiallyArmed: false);
        private readonly Queue<Move> path = new Queue<Move>();
        private readonly Queue<BlockEntity> jobs = new Queue<BlockEntity>();
        private readonly int[] target = new int[6];
        private BlockEntity selected;
        private bool running, sorting, moving, ready;
        private int previousSpeed, settleTicks;
        private double milliseconds;
        private uint revision;

        public event Action<string> OnLog;
        public event Action<PickPlaceState> OnStateChanged;
        public event Action<string> OnUartReply;
        public PickPlaceState State { get; private set; } = PickPlaceState.AwaitingArm;
        public SafetyState Safety => protocol.Safety;
        public bool IsBusy => running;
        public bool ExternalTwinSync { get; set; }
        public RobotArm6DOF Arm => arm;
        public BlockSpawner Spawner => spawner;
        public IReadOnlyList<SortingBinSensor> Bins => bins;
        public bool IsConfigured => arm != null && arm.IsConfigured && spawner != null && spawner.IsConfigured &&
                                    bins != null && bins.Length == 4 && Array.TrueForAll(bins, bin => bin != null);

        public Stm32Snapshot ProtocolSnapshot() => protocol.Snapshot();

        public void Configure(RobotArm6DOF robot, BlockSpawner tray, SortingBinSensor[] sensors)
        {
            arm = robot;
            spawner = tray;
            bins = sensors;
        }

        private void OnEnable()
        {
            ready = IsConfigured;
            if (!ready) return;
            spawner.BeforeReset += ResetWorkspace;
            SyncSafetyState();
        }

        private void OnDisable()
        {
            if (spawner == null) return;
            spawner.BeforeReset -= ResetWorkspace;
            if (ready) CancelJob();
            ready = false;
        }

        private void SyncSafetyState()
        {
            ChangeState(Safety switch
            {
                SafetyState.EmergencyStopped => PickPlaceState.EmergencyStopped,
                SafetyState.AwaitingArm => PickPlaceState.AwaitingArm,
                _ => PickPlaceState.Idle
            });
        }

        [ContextMenu("Simulation/ARM")] private void ArmFromInspector() { if (Application.isPlaying) ArmSystem(); }
        [ContextMenu("Simulation/Sort all")] private void SortFromInspector() { if (Application.isPlaying) StartSortAll(); }
        [ContextMenu("Simulation/Home")] private void HomeFromInspector() { if (Application.isPlaying) GoHome(); }
        [ContextMenu("Simulation/E-STOP")] private void StopFromInspector() { if (Application.isPlaying) TriggerEStop(); }
        [ContextMenu("Simulation/Release E-STOP")] private void ReleaseFromInspector() { if (Application.isPlaying) ReleaseEStop(); }
        [ContextMenu("Simulation/Reset tray")] private void ResetFromInspector() { if (Application.isPlaying) spawner.ResetTray(); }

        private void FixedUpdate()
        {
            if (!ready || ExternalTwinSync) return;
            milliseconds += Time.fixedDeltaTime * 1000.0;
            while (milliseconds >= STM32ProtocolEmulator.PeriodMs - 0.0001)
            {
                milliseconds -= STM32ProtocolEmulator.PeriodMs;
                Step();
            }
        }

        public CommandResult ExecuteCommand(string intent, string shape = null, string color = null)
        {
            switch (intent?.Trim().ToLowerInvariant())
            {
                case "phan_loai": return StartSortAll();
                case "gap_vat": return ExecutePickBlock(shape, color);
                case "ve_goc": return GoHome();
                case "dung_lai": return TriggerEStop();
                default: return CommandResult.Invalid;
            }
        }

        public CommandResult ExecutePickBlock(string shape, string color)
        {
            foreach (var pair in BlockSpawner.Inventory)
            {
                if (RobotConfig.ShapeId(pair.Shape) == shape && RobotConfig.ColorId(pair.Color) == color)
                    return ExecutePickBlock(pair.Shape, pair.Color);
            }
            return CommandResult.Invalid;
        }

        public CommandResult ExecutePickBlock(BlockShape shape, BlockColor color)
        {
            if (!BlockSpawner.Inventory.Contains((shape, color))) return CommandResult.Invalid;
            CommandResult result = CanStart();
            if (result != CommandResult.Accepted) return result;
            foreach (BlockEntity block in spawner.Blocks)
            {
                if (!Eligible(block) || block.Shape != shape || block.Color != color) continue;
                if (!PlanPick(block)) return CommandResult.Unreachable;
                Begin(false);
                return CommandResult.Accepted;
            }
            OnLog?.Invoke($"No block in tray: {shape}/{color}");
            return CommandResult.NotFound;
        }

        public CommandResult StartSortAll()
        {
            CommandResult result = CanStart();
            if (result != CommandResult.Accepted) return result;
            foreach (BlockEntity block in spawner.Blocks)
                if (Eligible(block)) jobs.Enqueue(block);
            if (jobs.Count == 0) return CommandResult.NotFound;
            Begin(true);
            return CommandResult.Accepted;
        }

        public CommandResult GoHome()
        {
            CommandResult result = CanStart();
            if (result != CommandResult.Accepted) return result;
            path.Enqueue(new Move(PickPlaceState.ReturnHome, RobotConfig.Home));
            Begin(false);
            return CommandResult.Accepted;
        }

        public CommandResult TriggerEStop()
        {
            if (!protocol.TriggerEStop()) return CommandResult.InvalidTransition;
            CancelJob();
            ChangeState(PickPlaceState.EmergencyStopped);
            OnLog?.Invoke("E-STOP activated");
            return CommandResult.Accepted;
        }

        public CommandResult ReleaseEStop()
        {
            if (!protocol.ReleaseEStop()) return CommandResult.InvalidTransition;
            ChangeState(PickPlaceState.AwaitingArm);
            return CommandResult.Accepted;
        }

        public CommandResult ArmSystem()
        {
            if (!protocol.ArmSystem()) return CommandResult.InvalidTransition;
            ChangeState(PickPlaceState.Idle);
            return CommandResult.Accepted;
        }

        // Submit only on the Unity thread. Raw protocol and scheduled pick/place are exclusive.
        public CommandResult SubmitUart(ReadOnlySpan<byte> bytes)
        {
            if (!ready) return CommandResult.NotReady;
            if (running) return CommandResult.Busy;
            protocol.Receive(bytes);
            return CommandResult.Accepted;
        }

        public CommandResult SubmitPs2(Ps2Frame frame)
        {
            if (!ready) return CommandResult.NotReady;
            if (running) return CommandResult.Busy;
            protocol.SetPs2Frame(frame);
            return CommandResult.Accepted;
        }

        private CommandResult CanStart()
        {
            if (!ready) return CommandResult.NotReady;
            if (Safety != SafetyState.Armed) return CommandResult.Locked;
            return running || spawner.IsResetting || !protocol.IsIdle ? CommandResult.Busy : CommandResult.Accepted;
        }

        private bool Eligible(BlockEntity block) =>
            block != null && block.isActiveAndEnabled && !block.IsHeld && spawner.InTray(block.transform.position);

        private void Begin(bool sortAll)
        {
            running = true;
            sorting = sortAll;
            previousSpeed = protocol.Speed;
            // Prevent stale PS2 input from taking ownership during a job.
            protocol.SetPs2Frame(default);
            Send("SPEED 4");
            // Fresh accepted job explicitly enables PWM at the frozen visual pose.
            SendPose(arm.Pose);
            DrainReplies(false);
        }

        private void Step()
        {
            uint before = revision;
            protocol.AdvanceBy(STM32ProtocolEmulator.PeriodMs);
            arm.ApplyProtocol(protocol);
            DrainReplies(!running);
            if (before != revision || !running) return;
            if (settleTicks != 0) { settleTicks--; return; }

            if (moving)
            {
                for (int i = 0; i < target.Length; i++)
                    if (!protocol.IsAtGoal(i, target[i])) return;
                moving = false;
                if (State == PickPlaceState.CloseGripper && !arm.TryGrip(selected))
                {
                    OnLog?.Invoke("Grasp failed: target did not occupy jaw capture region");
                    if (before != revision) return;
                    path.Clear();
                    path.Enqueue(new Move(PickPlaceState.ReturnHome, RobotConfig.Home));
                }
                else if (State == PickPlaceState.Release)
                {
                    arm.ReleaseGrip(spawner.BlocksRoot);
                    settleTicks = 12;
                    return;
                }
            }

            if (path.Count == 0 && sorting)
            {
                while (jobs.Count > 0)
                {
                    if (PlanPick(jobs.Dequeue())) break;
                    if (before != revision) return;
                }
            }

            if (path.Count == 0)
            {
                running = sorting = false;
                selected = null;
                Send(FormattableString.Invariant($"SPEED {previousSpeed}"));
                DrainReplies(false);
                ChangeState(PickPlaceState.Idle);
                return;
            }

            Move move = path.Dequeue();
            ChangeState(move.State);
            if (before != revision || !running) return;
            SendPose(move.Pose);
            moving = true;
            DrainReplies(false);
        }

        private bool PlanPick(BlockEntity block)
        {
            if (!Eligible(block)) return false;
            Vector3 pick = block.transform.position;
            float yaw = Mathf.Atan2(pick.x - RobotConfig.BaseWorld.x, pick.z - RobotConfig.BaseWorld.z) * Mathf.Rad2Deg;
            Vector3 highPick = new Vector3(pick.x, 0.098f, pick.z);
            Vector3 prePick = new Vector3(pick.x, pick.y + 0.024f, pick.z);
            var planned = new List<Move>();
            if (!Add(planned, PickPlaceState.Approach, highPick, yaw, RobotConfig.OpenGripper) ||
                !Add(planned, PickPlaceState.PreGrasp, prePick, yaw, RobotConfig.OpenGripper) ||
                !Vertical(planned, PickPlaceState.Descend, prePick, pick, yaw, RobotConfig.OpenGripper) ||
                !Add(planned, PickPlaceState.CloseGripper, pick, yaw, RobotConfig.ClosedGripper) ||
                !Vertical(planned, PickPlaceState.Lift, pick, prePick, yaw, RobotConfig.ClosedGripper) ||
                !Add(planned, PickPlaceState.Lift, highPick, yaw, RobotConfig.ClosedGripper))
            {
                OnLog?.Invoke($"Unreachable pickup: {block.name} at {RobotConfig.WorldToDrawing(pick)} cm");
                return false;
            }

            int binIndex = (int)block.Shape - 1;
            Vector3 nominal = RobotConfig.DrawingToWorld(RobotConfig.BinCentersCm[binIndex],
                RobotConfig.BinFloor + block.Size.y / 2 + 0.002f);
            // Bin 2/4 are close to the 90° yaw limit. Use forward-side slots.
            // Bin 1/3 upper bins bias subslots slightly inward toward base so all 4 real 3x6x3 cm blocks stay well inside L2+L3=27 cm with >=6mm landing clearance!
            bool sideBin = binIndex == 1 || binIndex == 3;
            bool rightBin = binIndex == 2 || binIndex == 3;
            float[] xSlots = rightBin ? new[] { -0.024f, 0.017f } : new[] { 0.024f, -0.017f };
            float[] zSlots = sideBin ? new[] { 0.020f, -0.020f } : new[] { -0.023f, 0.017f };
            bool dropFound = false;
            foreach (float z in zSlots)
            {
                foreach (float x in xSlots)
                {
                    Vector3 drop = nominal + new Vector3(x, 0, z);
                    if (SlotFree(drop, block) && TryAddDrop(planned, drop))
                    {
                        dropFound = true;
                        break;
                    }
                }
                if (dropFound) break;
            }

            if (!dropFound)
            {
                OnLog?.Invoke($"Bin {binIndex + 1}: no reachable free slot within mechanical limits");
                return false;
            }
            planned.Add(new Move(PickPlaceState.ReturnHome, RobotConfig.Home));
            foreach (Move move in planned) path.Enqueue(move);
            selected = block;
            return true;
        }

        private bool SlotFree(Vector3 drop, BlockEntity candidate)
        {
            foreach (BlockEntity block in spawner.Blocks)
            {
                if (block == null || block == candidate || block.IsHeld) continue;
                Vector3 d = drop - block.transform.position;
                if (Mathf.Abs(d.x) < (block.Size.x + candidate.Size.x) / 2 + 0.004f &&
                    Mathf.Abs(d.z) < (block.Size.z + candidate.Size.z) / 2 + 0.004f) return false;
            }
            return true;
        }

        private static bool TryAddDrop(List<Move> planned, Vector3 drop)
        {
            float yaw = Mathf.Atan2(drop.x - RobotConfig.BaseWorld.x, drop.z - RobotConfig.BaseWorld.z) * Mathf.Rad2Deg;
            float roll = Mathf.Clamp(yaw, RobotConfig.Joints[3].Min, RobotConfig.Joints[3].Max);
            Vector3 high = new Vector3(drop.x, 0.098f, drop.z);
            Vector3 preDrop = new Vector3(drop.x, drop.y + 0.024f, drop.z);
            var tail = new List<Move>();
            if (!Add(tail, PickPlaceState.MoveToBin, high, roll, RobotConfig.ClosedGripper) ||
                !Add(tail, PickPlaceState.MoveToBin, preDrop, roll, RobotConfig.ClosedGripper) ||
                !Vertical(tail, PickPlaceState.MoveToBin, preDrop, drop, roll, RobotConfig.ClosedGripper) ||
                !Add(tail, PickPlaceState.Release, drop, roll, RobotConfig.OpenGripper) ||
                !Vertical(tail, PickPlaceState.ReturnHome, drop, preDrop, roll, RobotConfig.OpenGripper) ||
                !Add(tail, PickPlaceState.ReturnHome, high, roll, RobotConfig.OpenGripper))
                return false;
            planned.AddRange(tail);
            return true;
        }

        private static bool Vertical(List<Move> moves, PickPlaceState state, Vector3 from, Vector3 to, float roll, float jaw)
        {
            for (int i = 1; i <= 3; i++)
                if (!Add(moves, state, Vector3.Lerp(from, to, i / 3f), roll, jaw)) return false;
            return true;
        }

        private static bool Add(List<Move> moves, PickPlaceState state, Vector3 position, float roll, float jaw)
        {
            if (Kinematics6DOF.SolveDown(position, roll, jaw, out JointPose pose) != IkFailure.None) return false;
            moves.Add(new Move(state, pose));
            return true;
        }

        private void Send(string command)
        {
            protocol.ReceiveAscii(command + "\n");
            protocol.Pump();
        }

        private void SendPose(JointPose pose)
        {
            for (int i = 0; i < target.Length; i++) target[i] = RobotConfig.JointToServo(i, pose[i]);
            Send(FormattableString.Invariant($"ALL {target[0]} {target[1]} {target[2]} {target[3]} {target[4]} {target[5]}"));
        }

        private void DrainReplies(bool publish)
        {
            while (protocol.TryReadReply(out string reply))
                if (publish) OnUartReply?.Invoke(reply);
        }

        private void ResetWorkspace()
        {
            CancelJob();
            foreach (SortingBinSensor bin in bins) bin.ResetCounts();
            if (Safety == SafetyState.Armed) ChangeState(PickPlaceState.Idle);
        }

        private void CancelJob()
        {
            revision++;
            bool restoreSpeed = running;
            running = sorting = moving = false;
            settleTicks = 0;
            path.Clear();
            jobs.Clear();
            selected = null;
            protocol.ClearMotion();
            if (restoreSpeed)
            {
                Send(FormattableString.Invariant($"SPEED {previousSpeed}"));
                DrainReplies(false);
            }
            if (arm != null && spawner != null) arm.ReleaseGrip(spawner.BlocksRoot);
        }

        private void ChangeState(PickPlaceState next)
        {
            if (State == next) return;
            State = next;
            OnStateChanged?.Invoke(next);
        }
    }
}
