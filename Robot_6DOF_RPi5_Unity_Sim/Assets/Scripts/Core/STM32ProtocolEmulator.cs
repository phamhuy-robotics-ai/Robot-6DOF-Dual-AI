using System;
using System.Collections.Generic;
using System.Globalization;

namespace HuyRobotics.Sim
{
    public enum SafetyState { Armed, EmergencyStopped, AwaitingArm }

    public readonly struct Ps2Frame
    {
        public readonly bool Valid;
        // Logical bits are active high. Axes use firmware byte values, neutral = 128.
        public readonly ushort Buttons;
        public readonly byte LX, LY, RX, RY;

        public Ps2Frame(bool valid, ushort buttons, byte lx = 128, byte ly = 128, byte rx = 128, byte ry = 128)
        {
            Valid = valid;
            Buttons = buttons;
            LX = lx;
            LY = ly;
            RX = rx;
            RY = ry;
        }
    }

    public sealed class Stm32Snapshot
    {
        public readonly long TimeMs;
        public readonly SafetyState Safety;
        public readonly bool PcaOk, Ps2Ok, Ps2Armed, SoftArming, LedOn;
        public readonly int Speed;
        public readonly IReadOnlyList<int> Current, Goals;

        internal Stm32Snapshot(long timeMs, SafetyState safety, bool ps2Ok,
            bool ps2Armed, bool softArming, bool ledOn, int speed, int[] current, int[] goals)
        {
            TimeMs = timeMs;
            Safety = safety;
            PcaOk = true;
            Ps2Ok = ps2Ok;
            Ps2Armed = ps2Armed;
            SoftArming = softArming;
            LedOn = ledOn;
            Speed = speed;
            Current = Array.AsReadOnly((int[])current.Clone());
            Goals = Array.AsReadOnly((int[])goals.Clone());
        }

        public bool PwmEnabled(int joint) => Current[joint] >= 0;

        public int PwmTicks(int joint)
        {
            int angle = Current[joint];
            return angle < 0 ? 0 : ((500 + angle * 2000 / 180) * 25 + 61) / 122;
        }
    }

    public sealed class STM32ProtocolEmulator
    {
        public const int PeriodMs = 20, ArmStaggerMs = 80, Baud = 115200;
        public const ushort Select = 0x0001, Start = 0x0008, Right = 0x0020, Left = 0x0080,
            R2 = 0x0200, R1 = 0x0800;

        private const int RingSize = 256;
        private const int ServiceBudget = 128;
        private readonly Queue<string> replies = new Queue<string>();
        private readonly byte[] ring = new byte[RingSize];
        private readonly char[] line = new char[95];
        private readonly int[] current = { -1, -1, -1, -1, -1, -1 };
        private readonly int[] goals = { -1, -1, -1, -1, -1, -1 };
        private int head, tail, used, armIndex;
        private int? remainingUartBudget;
        private bool rxError, discard, softArming, uartHome;
        private long now, nextTick = PeriodMs, nextArm, activityUntil;
        private bool ps2Armed, ps2Ok, havePreviousButtons;
        private ushort previousButtons;
        private Ps2Frame ps2;

        public SafetyState Safety { get; private set; }

        public STM32ProtocolEmulator(bool initiallyArmed = true)
        {
            // Standalone firmware parity and the workbench boot interlock use separate initial states.
            Safety = initiallyArmed ? SafetyState.Armed : SafetyState.AwaitingArm;
        }
        public int Speed { get; private set; } = 180;
        public Stm32Snapshot Snapshot() => new Stm32Snapshot(now, Safety, ps2Ok, ps2Armed,
            softArming, activityUntil > now || ps2Armed || (now / 500 & 1) == 0, Speed, current, goals);

        public bool TryReadReply(out string reply) => replies.TryDequeue(out reply);
        public bool IsAtGoal(int joint, int raw) => current[joint] == raw && goals[joint] == raw;
        public bool PwmEnabled(int joint) => current[joint] >= 0;
        internal int CurrentAngle(int joint) => current[joint];
        internal bool IsIdle
        {
            get
            {
                if (head != tail || used != 0 || discard || rxError || softArming || remainingUartBudget.HasValue) return false;
                for (int i = 0; i < current.Length; i++)
                    if (goals[i] != current[i]) return false;
                return true;
            }
        }

        internal void ClearMotion()
        {
            softArming = uartHome = false;
            ClearInput();
            replies.Clear();
            SetAllOff();
        }

        // Feed simulates ISR enqueue. Call Pump or AdvanceBy on the owning thread to service it.
        public void ReceiveByte(byte value)
        {
            int next = (head + 1) & (RingSize - 1);
            if (next == tail) { rxError = true; return; }
            ring[head] = value;
            head = next;
        }

        public void Receive(ReadOnlySpan<byte> bytes)
        {
            foreach (byte value in bytes) ReceiveByte(value);
        }

        public void ReceiveAscii(string text)
        {
            if (text == null) throw new ArgumentNullException(nameof(text));
            foreach (char c in text) ReceiveByte(c <= 127 ? (byte)c : byte.MaxValue);
        }

        public void SignalReceiveError() => rxError = true;
        public void SetPs2Frame(Ps2Frame frame) => ps2 = frame;

        public void AdvanceBy(int milliseconds)
        {
            if (milliseconds < 0) throw new ArgumentOutOfRangeException(nameof(milliseconds));
            long end = now + milliseconds;
            Pump();
            while (now < end)
            {
                now = Math.Min(end, softArming ? nextArm : nextTick);
                Pump();
            }
        }

        public void Pump()
        {
            if (softArming)
            {
                if (now < nextArm) return;
                bool resumePs2Tick = !uartHome;
                ContinueSoftArm();
                if (softArming) return;
                if (resumePs2Tick && Safety == SafetyState.Armed) StepServos();
            }

            ServiceUart();
            if (softArming || now < nextTick) return;
            nextTick = now + PeriodMs;
            ServicePs2();
            if (!softArming && Safety == SafetyState.Armed) StepServos();
        }

        public bool TriggerEStop()
        {
            if (Safety == SafetyState.EmergencyStopped) return false;
            Safety = SafetyState.EmergencyStopped;
            ClearMotion();
            return true;
        }

        public bool ReleaseEStop()
        {
            if (Safety != SafetyState.EmergencyStopped) return false;
            Safety = SafetyState.AwaitingArm;
            ClearInput();
            return true;
        }

        public bool ArmSystem()
        {
            if (Safety != SafetyState.AwaitingArm) return false;
            ClearInput();
            Safety = SafetyState.Armed;
            return true;
        }

        private void ClearInput()
        {
            tail = head;
            used = 0;
            remainingUartBudget = null;
            discard = rxError = false;
            // A held PS2 START is not a new edge across a simulator safety transition.
            havePreviousButtons = false;
        }

        private void ServiceUart()
        {
            int budget = remainingUartBudget ?? ServiceBudget;
            bool resuming = remainingUartBudget.HasValue;
            remainingUartBudget = null;
            if (!resuming && rxError)
            {
                tail = head;
                rxError = false;
                used = 0;
                discard = true;
            }

            while (tail != head && budget-- > 0)
            {
                byte c = ring[tail];
                tail = (tail + 1) & (RingSize - 1);
                if (c == 10)
                {
                    if (!discard && used > 0) HandleLine(new string(line, 0, used));
                    used = 0;
                    discard = false;
                    if (softArming)
                    {
                        remainingUartBudget = budget;
                        return;
                    }
                }
                else if (c != 13)
                {
                    if (c < 32 || c > 126 || used >= line.Length)
                    {
                        discard = true;
                        used = 0;
                    }
                    else if (!discard) line[used++] = (char)c;
                }
            }
        }

        private void Reply(string response) => replies.Enqueue(response + "\n");

        private static bool Parse(string text, int min, int max, out int number) =>
            int.TryParse(text, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out number)
            && number >= min && number <= max;

        private bool MotionAllowed()
        {
            if (Safety == SafetyState.Armed) return true;
            Reply(Safety == SafetyState.EmergencyStopped ? "ERR ESTOP" : "ERR ARM");
            return false;
        }

        private void HandleLine(string command)
        {
            string[] args = command.Split(new[] { ' ', '\t', ',' }, StringSplitOptions.RemoveEmptyEntries);
            if (args.Length == 0) return;
            if (args.Length > 8) { Reply("ERR ARGS"); return; }

            if (args.Length == 1)
            {
                switch (args[0])
                {
                    case "PING":
                        activityUntil = now + 60;
                        Reply("OK PONG");
                        return;
                    case "STATUS":
                        Reply(FormattableString.Invariant($"OK STATUS pca=1 ps2={(ps2Ok ? 1 : 0)} armed={(ps2Armed ? 1 : 0)} spd={Speed} s1={current[0]} s2={current[1]} s3={current[2]} s4={current[3]} s5={current[4]} s6={current[5]}"));
                        return;
                    case "OFF":
                        SetAllOff();
                        Reply("OK OFF");
                        return;
                    case "HOME":
                        if (MotionAllowed()) BeginSoftArm(true);
                        return;
                }
            }

            if (args.Length == 2 && args[0] == "SPEED" && Parse(args[1], 1, 180, out int speed))
            {
                Speed = speed;
                Reply(FormattableString.Invariant($"OK SPEED={speed}"));
                return;
            }

            if (args.Length == 7 && args[0] == "ALL")
            {
                Span<int> values = stackalloc int[6];
                for (int i = 0; i < values.Length; i++)
                {
                    if (Parse(args[i + 1], 0, 180, out values[i])) continue;
                    Reply("ERR ANGLE");
                    return;
                }
                if (!MotionAllowed()) return;
                values.CopyTo(goals.AsSpan());
                activityUntil = now + 80;
                Reply("OK ALL");
                return;
            }

            if (args.Length == 2 && Parse(args[0], 1, 6, out int joint) && Parse(args[1], 0, 180, out int angle))
            {
                if (!MotionAllowed()) return;
                goals[joint - 1] = angle;
                activityUntil = now + 80;
                Reply(FormattableString.Invariant($"OK S{joint}={angle}"));
                return;
            }

            Reply("ERR CMD");
        }

        private void SetAllOff()
        {
            ps2Armed = false;
            Array.Fill(current, -1);
            Array.Fill(goals, -1);
        }

        private void BeginSoftArm(bool home)
        {
            armIndex = 0;
            softArming = true;
            uartHome = home;
            ContinueSoftArm();
        }

        private void ContinueSoftArm()
        {
            while (armIndex < current.Length)
            {
                int i = armIndex++;
                if (current[i] >= 0) { goals[i] = current[i]; continue; }
                goals[i] = current[i] = 90;
                nextArm = now + ArmStaggerMs;
                return;
            }

            softArming = false;
            ps2Armed = true;
            activityUntil = now + (uartHome ? 100 : 120);
            if (uartHome)
            {
                Array.Fill(goals, 90);
                Reply("OK HOME");
            }
        }

        private void StepServos()
        {
            for (int i = 0; i < current.Length; i++)
            {
                if (goals[i] < 0 || current[i] < 0) current[i] = goals[i];
                else current[i] += Math.Clamp(goals[i] - current[i], -Speed, Speed);
            }
        }

        private void ServicePs2()
        {
            ps2Ok = ps2.Valid;
            if (!ps2Ok) { havePreviousButtons = false; return; }
            ushort pressed = havePreviousButtons ? (ushort)(ps2.Buttons & ~previousButtons) : (ushort)0;
            previousButtons = ps2.Buttons;
            havePreviousButtons = true;
            if ((pressed & Select) != 0) { SetAllOff(); return; }
            if (Safety != SafetyState.Armed) return;
            if ((pressed & Start) != 0) { BeginSoftArm(false); return; }
            if (!ps2Armed) return;

            Span<int> delta = stackalloc int[6]
            {
                AxisDelta(ps2.LX, 12), -AxisDelta(ps2.LY, 10),
                -AxisDelta(ps2.RY, 10), AxisDelta(ps2.RX, 14),
                ButtonsDelta(Right, Left), ButtonsDelta(R1, R2)
            };

            for (int i = 0; i < delta.Length; i++)
            {
                if (delta[i] == 0) continue;
                goals[i] = Math.Clamp((current[i] < 0 ? 90 : current[i]) + delta[i], 0, 180);
                activityUntil = now + 80;
            }
        }

        private int ButtonsDelta(ushort positive, ushort negative) =>
            ((ps2.Buttons & positive) != 0 ? 14 : 0) - ((ps2.Buttons & negative) != 0 ? 14 : 0);

        private static int AxisDelta(byte raw, int max)
        {
            int value = raw - 128;
            int magnitude = Math.Min(Math.Abs(value), 127);
            return magnitude <= 22 ? 0 : Math.Sign(value) * ((magnitude - 22) * max + 104) / 105;
        }
    }
}
