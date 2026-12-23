using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using System.Text.RegularExpressions;
using UnityEngine;

namespace HuyRobotics.Sim
{
    public struct VoiceParseResult
    {
        public bool Accepted;
        public string Intent;
        public string Shape;
        public string Color;
        public int TargetBin;
        public float IntentConfidence;
        public float ShapeConfidence;
        public float ColorConfidence;
        public string Note;
        public string Mode;
        public string RawText;
    }

    /// <summary>
    /// Vietnamese 13-intent / 27-prompt Voice Command Router.
    /// Runs 100% offline with built-in C# parser OR queries live HTTP bridge POST /voice/infer,
    /// enforces hard rejections (nhieu_nen, conf < 0.65, missing_target, invalid_pair, half-duplex mute),
    /// and dispatches all 13 intents cleanly to PickPlaceStateMachine & STM32 UART2 protocol.
    /// </summary>
    public sealed class VoiceCommandRouter : MonoBehaviour
    {
        public const float DefaultMinConfidence = 0.65f;
        public const int DirectBaseStepDeg = 15;
        public const float DirectCartesianStepMeters = 0.025f;

        public static readonly string[] AllIntents =
        {
            "nhieu_nen", "gap_vat", "phan_loai", "dung_lai", "ve_goc",
            "sang_trai", "sang_phai", "nang_len", "ha_xuong",
            "vuon_ra", "thu_lai", "mo_kep", "dong_kep"
        };

        public static readonly (string Intent, string Shape, string Color, string Phrase)[] CanonicalPrompts =
        {
            ("phan_loai", "none", "none", "Robot phân loại tất cả"),
            ("dung_lai", "none", "none", "Robot dừng lại"),
            ("ve_goc", "none", "none", "Robot về vị trí gốc"),
            ("sang_trai", "none", "none", "Quay sang trái"),
            ("sang_phai", "none", "none", "Quay sang phải"),
            ("nang_len", "none", "none", "Nâng tay lên"),
            ("ha_xuong", "none", "none", "Hạ tay xuống"),
            ("vuon_ra", "none", "none", "Vươn ra trước"),
            ("thu_lai", "none", "none", "Thu tay lại"),
            ("mo_kep", "none", "none", "Mở kẹp ra"),
            ("dong_kep", "none", "none", "Đóng kẹp lại"),
            ("gap_vat", "vuong", "do", "Gắp khối vuông màu đỏ"),
            ("gap_vat", "vuong", "trang", "Gắp khối vuông màu trắng"),
            ("gap_vat", "tam_giac", "do", "Gắp khối tam giác màu đỏ"),
            ("gap_vat", "tam_giac", "trang", "Gắp khối tam giác màu trắng"),
            ("gap_vat", "tru_tron", "xanh_la", "Gắp trụ tròn xanh lá"),
            ("gap_vat", "tru_tron", "trang", "Gắp trụ tròn màu trắng"),
            ("gap_vat", "chu_nhat", "do", "Gắp chữ nhật màu đỏ"),
            ("gap_vat", "chu_nhat", "vang", "Gắp chữ nhật màu vàng"),
            ("gap_vat", "chu_nhat", "xanh_la", "Gắp chữ nhật xanh lá"),
            ("gap_vat", "chu_nhat", "xanh_duong", "Gắp chữ nhật xanh dương"),
            ("gap_vat", "vuong", "do", "Lấy hình vuông đỏ"),
            ("gap_vat", "tru_tron", "xanh_la", "Lấy hình trụ xanh lá"),
            ("gap_vat", "chu_nhat", "xanh_duong", "Lấy khối chữ nhật xanh dương"),
            ("gap_vat", "tam_giac", "trang", "Lấy tam giác trắng"),
            ("nhieu_nen", "none", "none", "Một hai ba bốn năm sáu"),
            ("nhieu_nen", "none", "none", "Hôm nay thử nghiệm cánh tay máy")
        };

        private static readonly Dictionary<string, HashSet<string>> ValidPairs =
            new Dictionary<string, HashSet<string>>
            {
                ["vuong"] = new HashSet<string> { "do", "trang" },
                ["tam_giac"] = new HashSet<string> { "do", "trang" },
                ["tru_tron"] = new HashSet<string> { "xanh_la", "trang" },
                ["chu_nhat"] = new HashSet<string> { "do", "vang", "xanh_la", "xanh_duong" }
            };

        private static readonly Dictionary<string, (string Intent, string Shape, string Color)> ExactPromptMap = BuildExactPromptMap();

        [SerializeField] private PickPlaceStateMachine machine;
        [SerializeField] private AIBridgeClient bridgeClient;
        [SerializeField] private RobotSpeechFeedback speechFeedback;
        [SerializeField] private bool useLiveBridge;
        [SerializeField] private float minConfidence = DefaultMinConfidence;

        private int requestCounter;
        private int safetyEpoch;
        private PickPlaceState lastObservedState = PickPlaceState.AwaitingArm;
        private bool subscribedToMachine;

        public VoiceParseResult LastResult { get; private set; }
        public CommandResult LastExecutionResult { get; private set; } = CommandResult.Accepted;
        public int SafetyEpoch => safetyEpoch;
        public bool UseLiveBridge
        {
            get => useLiveBridge;
            set => useLiveBridge = value;
        }

        public event Action<VoiceParseResult, CommandResult, string> OnCommandProcessed;

        public void Configure(
            PickPlaceStateMachine stateMachine,
            AIBridgeClient client,
            RobotSpeechFeedback feedback)
        {
            if (subscribedToMachine) UnsubscribeSafetyEvents();
            machine = stateMachine;
            bridgeClient = client;
            speechFeedback = feedback;
            if (isActiveAndEnabled) SubscribeSafetyEvents();
        }

        private void Awake()
        {
            if (machine == null) machine = FindFirstObjectByType<PickPlaceStateMachine>();
            if (bridgeClient == null) bridgeClient = FindFirstObjectByType<AIBridgeClient>();
            if (speechFeedback == null) speechFeedback = FindFirstObjectByType<RobotSpeechFeedback>();
        }

        private void OnEnable()
        {
            if (machine == null) machine = FindFirstObjectByType<PickPlaceStateMachine>();
            SubscribeSafetyEvents();
        }

        private void OnDisable()
        {
            InvalidatePendingRequests();
            UnsubscribeSafetyEvents();
        }

        public void InvalidatePendingRequests()
        {
            safetyEpoch++;
        }

        private void SubscribeSafetyEvents()
        {
            if (subscribedToMachine || machine == null) return;
            lastObservedState = machine.State;
            machine.OnStateChanged += HandleMachineStateChanged;
            machine.OnUartReply += HandleMachineUartReply;
            if (machine.Spawner != null) machine.Spawner.BeforeReset += HandleBeforeTrayReset;
            subscribedToMachine = true;
        }

        private void UnsubscribeSafetyEvents()
        {
            if (!subscribedToMachine || machine == null) return;
            machine.OnStateChanged -= HandleMachineStateChanged;
            machine.OnUartReply -= HandleMachineUartReply;
            if (machine.Spawner != null) machine.Spawner.BeforeReset -= HandleBeforeTrayReset;
            subscribedToMachine = false;
        }

        private void HandleMachineStateChanged(PickPlaceState nextState)
        {
            bool isSafetyBoundary =
                nextState == PickPlaceState.EmergencyStopped ||
                nextState == PickPlaceState.AwaitingArm ||
                lastObservedState == PickPlaceState.EmergencyStopped ||
                lastObservedState == PickPlaceState.AwaitingArm;
            lastObservedState = nextState;
            if (isSafetyBoundary) safetyEpoch++;
        }

        private void HandleMachineUartReply(string reply)
        {
            if (!string.IsNullOrEmpty(reply) && reply.IndexOf("OK OFF", StringComparison.Ordinal) >= 0)
                safetyEpoch++;
        }

        private void HandleBeforeTrayReset()
        {
            safetyEpoch++;
        }

        public static bool IsValidBlockPair(string shape, string color) =>
            !string.IsNullOrEmpty(shape) && ValidPairs.TryGetValue(shape, out var set) && set.Contains(color);

        public static int TargetBinForShape(string shape) => shape switch
        {
            "vuong" => 1,
            "tam_giac" => 2,
            "chu_nhat" => 3,
            "tru_tron" => 4,
            _ => 0
        };

        public static string NormalizeVietnamese(string text)
        {
            if (string.IsNullOrWhiteSpace(text)) return string.Empty;
            string s = text.Trim().Replace('đ', 'd').Replace('Đ', 'D').Normalize(NormalizationForm.FormD);
            var sb = new StringBuilder(s.Length);
            foreach (char ch in s)
            {
                UnicodeCategory cat = CharUnicodeInfo.GetUnicodeCategory(ch);
                if (cat == UnicodeCategory.NonSpacingMark) continue;
                char lower = char.ToLowerInvariant(ch);
                if ((lower >= 'a' && lower <= 'z') || (lower >= '0' && lower <= '9'))
                    sb.Append(lower);
                else
                    sb.Append(' ');
            }
            return Regex.Replace(sb.ToString(), @"\s+", " ").Trim();
        }

        private static Dictionary<string, (string, string, string)> BuildExactPromptMap()
        {
            var map = new Dictionary<string, (string, string, string)>();
            foreach (var p in CanonicalPrompts)
                map[NormalizeVietnamese(p.Phrase)] = (p.Intent, p.Shape, p.Color);
            return map;
        }

        /// <summary>
        /// Pure static Vietnamese parser + domain validator (matches bridge/unity_ai_bridge.py 100%).
        /// Safe for EditMode unit tests and offline PlayMode execution.
        /// </summary>
        public static VoiceParseResult ParseTextOffline(string text, float minConf = DefaultMinConfidence)
        {
            string norm = NormalizeVietnamese(text);
            if (string.IsNullOrEmpty(norm))
                return Validate("nhieu_nen", "none", "none", 0.95f, 0.95f, 0.95f, minConf, "local_rule", text);

            if (ExactPromptMap.TryGetValue(norm, out var exact))
            {
                float iConf = exact.Intent == "nhieu_nen" ? 0.96f : 0.98f;
                return Validate(exact.Intent, exact.Shape, exact.Color, iConf, 0.97f, 0.97f, minConf, "local_rule", text);
            }

            string intent = "nhieu_nen";
            string shape = "none";
            string color = "none";
            float ic = 0.91f, sc = 0.95f, cc = 0.95f;

            if (Regex.IsMatch(norm, @"\b(?:dung\s+lai|dung\s+khan(?:\s+cap)?|dung\s+ngay|ngung\s+lai|estop|stop)\b") || norm == "dung")
                (intent, ic) = ("dung_lai", 0.96f);
            else if (Regex.IsMatch(norm, @"\b(?:phan\s+loai|xep\s+loai|tu\s+dong\s+phan\s+loai)\b"))
                (intent, ic) = ("phan_loai", 0.95f);
            else if (Regex.IsMatch(norm, @"\b(?:ve\s+vi\s+tri\s+goc|ve\s+goc|ve\s+home|ve\s+ban\s+dau|vi\s+tri\s+goc|home)\b"))
                (intent, ic) = ("ve_goc", 0.95f);
            else if (Regex.IsMatch(norm, @"\b(?:mo\s+kep|nha\s+vat|nha\s+ra|tha\s+vat|tha\s+ra|mo\s+ngam)\b"))
                (intent, ic) = ("mo_kep", 0.95f);
            else if (Regex.IsMatch(norm, @"\b(?:dong\s+kep|kep\s+lai|kep\s+chat|bop\s+kep|dong\s+ngam)\b"))
                (intent, ic) = ("dong_kep", 0.95f);
            else if (Regex.IsMatch(norm, @"\b(?:sang\s+trai|quay\s+trai|xoay\s+trai|re\s+trai|ben\s+trai)\b"))
                (intent, ic) = ("sang_trai", 0.95f);
            else if (Regex.IsMatch(norm, @"\b(?:sang\s+phai|quay\s+phai|xoay\s+phai|re\s+phai|ben\s+phai)\b"))
                (intent, ic) = ("sang_phai", 0.95f);
            else if (Regex.IsMatch(norm, @"\b(?:nang\s+tay\s+len|nang\s+len|nang\s+tay|dua\s+len|len\s+cao|nang\s+cao)\b"))
                (intent, ic) = ("nang_len", 0.95f);
            else if (Regex.IsMatch(norm, @"\b(?:ha\s+tay\s+xuong|ha\s+xuong|ha\s+tay|dua\s+xuong|xuong\s+thap|ha\s+thap)\b"))
                (intent, ic) = ("ha_xuong", 0.95f);
            else if (Regex.IsMatch(norm, @"\b(?:vuon\s+ra|vuon\s+tay|vuon\s+toi|tien\s+toi|dua\s+ra\s+truoc)\b"))
                (intent, ic) = ("vuon_ra", 0.95f);
            else if (Regex.IsMatch(norm, @"\b(?:thu\s+tay|thu\s+lai|keo\s+lai|rut\s+lai|lui\s+lai)\b"))
                (intent, ic) = ("thu_lai", 0.95f);
            else if (Regex.IsMatch(norm, @"\b(?:gap|lay|nhat|chon|bat)\b"))
            {
                intent = "gap_vat";
                shape = ExtractShape(norm);
                color = ExtractColor(norm);
                ic = (shape != "none" || color != "none") ? 0.94f : 0.85f;
                sc = 0.96f;
                cc = 0.96f;
            }
            else if (norm == "trai" || norm == "phai" || norm == "len" || norm == "xuong" || norm == "kep")
            {
                intent = norm switch
                {
                    "trai" => "sang_trai",
                    "phai" => "sang_phai",
                    "len" => "nang_len",
                    "xuong" => "ha_xuong",
                    _ => "dong_kep"
                };
                ic = 0.50f;
            }

            return Validate(intent, shape, color, ic, sc, cc, minConf, "local_rule", text);
        }

        public static VoiceParseResult Validate(
            string intent,
            string shape,
            string color,
            float iConf,
            float sConf,
            float cConf,
            float minConf,
            string mode,
            string rawText)
        {
            if (Array.IndexOf(AllIntents, intent) < 0) intent = "nhieu_nen";
            if (string.IsNullOrEmpty(shape)) shape = "none";
            if (string.IsNullOrEmpty(color)) color = "none";

            bool accepted;
            string note = "ok";

            if (intent == "nhieu_nen")
            {
                accepted = false;
                shape = "none";
                color = "none";
                note = "ok";
            }
            else if (iConf < minConf)
            {
                accepted = false;
                if (intent != "gap_vat") { shape = "none"; color = "none"; }
                note = "low_confidence";
            }
            else if (intent == "gap_vat")
            {
                accepted = true;
                if (shape == "none" && color == "none")
                {
                    accepted = false;
                    note = "missing_target";
                }
                else if (shape != "none" && color != "none" && !IsValidBlockPair(shape, color))
                {
                    accepted = false;
                    note = $"invalid_pair:{shape}+{color}";
                }
            }
            else
            {
                accepted = true;
                shape = "none";
                color = "none";
            }

            return new VoiceParseResult
            {
                Accepted = accepted,
                Intent = intent,
                Shape = shape,
                Color = color,
                TargetBin = (accepted && intent == "gap_vat") ? TargetBinForShape(shape) : 0,
                IntentConfidence = iConf,
                ShapeConfidence = sConf,
                ColorConfidence = cConf,
                Note = note,
                Mode = mode,
                RawText = rawText ?? string.Empty
            };
        }

        private static string ExtractShape(string norm)
        {
            if (Regex.IsMatch(norm, @"\b(?:hinh\s+|khoi\s+)?chu\s+nhat\b")) return "chu_nhat";
            if (Regex.IsMatch(norm, @"\b(?:hinh\s+|khoi\s+)?tam\s+giac\b")) return "tam_giac";
            if (Regex.IsMatch(norm, @"\b(?:tru\s+tron|hinh\s+tru|khoi\s+tru|ong\s+tru|hinh\s+tron|tru)\b")) return "tru_tron";
            if (Regex.IsMatch(norm, @"\b(?:hinh\s+|khoi\s+)?vuong\b")) return "vuong";
            return "none";
        }

        private static string ExtractColor(string norm)
        {
            if (Regex.IsMatch(norm, @"\bxanh\s+(?:la|luc|cay)\b")) return "xanh_la";
            if (Regex.IsMatch(norm, @"\bxanh\s+(?:duong|nuoc\s+bien|bien|da\s+troi|lam)\b")) return "xanh_duong";
            if (Regex.IsMatch(norm, @"\b(?:mau\s+)?vang\b")) return "vang";
            if (Regex.IsMatch(norm, @"\b(?:mau\s+)?trang\b")) return "trang";
            if (Regex.IsMatch(norm, @"\b(?:mau\s+)?do\b")) return "do";
            return "none";
        }

        /// <summary>
        /// Submits a Vietnamese voice text command.
        /// Emergency stop ("dung_lai") ALWAYS pre-empts locally in 0 ms (bypassing half-duplex mute and HTTP Bridge)
        /// and bumps safetyEpoch to cancel any in-flight async HTTP requests.
        /// Async HTTP callbacks verify capturedEpoch == safetyEpoch before executing.
        /// </summary>
        public void SubmitTextCommand(string text, bool bypassHalfDuplex = false)
        {
            string raw = text ?? string.Empty;
            VoiceParseResult quickPreview = ParseTextOffline(raw, minConfidence);

            // Local E-STOP pre-emption (0 ms): bypasses half-duplex mute AND Live HTTP Bridge
            if (quickPreview.Accepted && quickPreview.Intent == "dung_lai")
            {
                safetyEpoch++;
                quickPreview.Mode = useLiveBridge ? "local_estop_preempt" : quickPreview.Mode;
                ExecuteParsedResult(quickPreview);
                return;
            }

            // Half-duplex lock: block non-E-STOP commands while robot is speaking
            if (!bypassHalfDuplex && speechFeedback != null && speechFeedback.IsSpeaking)
            {
                var muted = new VoiceParseResult
                {
                    Accepted = false,
                    Intent = quickPreview.Intent,
                    Shape = "none",
                    Color = "none",
                    IntentConfidence = quickPreview.IntentConfidence,
                    Note = "half_duplex_muted",
                    Mode = "half_duplex_lock",
                    RawText = raw
                };
                LastResult = muted;
                LastExecutionResult = CommandResult.Busy;
                OnCommandProcessed?.Invoke(muted, CommandResult.Busy, "Đang khóa mic bán song công (robot đang phát phản hồi).");
                return;
            }

            if (useLiveBridge && bridgeClient != null)
            {
                string reqId = $"u_v{++requestCounter:D4}";
                int capturedEpoch = safetyEpoch;
                bridgeClient.InferVoiceText(raw, minConfidence, reqId, (resp, err) =>
                {
                    if (capturedEpoch != safetyEpoch ||
                        (machine != null && machine.Safety != SafetyState.Armed))
                    {
                        var discarded = new VoiceParseResult
                        {
                            Accepted = false,
                            Intent = (resp != null && !string.IsNullOrEmpty(resp.intent)) ? resp.intent : quickPreview.Intent,
                            Shape = "none",
                            Color = "none",
                            IntentConfidence = (resp != null && resp.confidence != null) ? resp.confidence.intent : 0f,
                            Note = "stale_after_safety_event",
                            Mode = "http_discarded",
                            RawText = raw
                        };
                        LastResult = discarded;
                        LastExecutionResult = CommandResult.Locked;
                        const string staleMsg = "[VOICE] Hủy phản hồi HTTP cũ (trước sự kiện E-STOP/ARM)";
                        Debug.Log(staleMsg);
                        OnCommandProcessed?.Invoke(discarded, CommandResult.Locked, staleMsg);
                        return;
                    }

                    if (resp != null && resp.ok)
                    {
                        VoiceParseResult parsed = Validate(
                            resp.intent,
                            resp.shape,
                            resp.color,
                            resp.confidence != null ? resp.confidence.intent : 0f,
                            resp.confidence != null ? resp.confidence.shape : 0f,
                            resp.confidence != null ? resp.confidence.color : 0f,
                            minConfidence,
                            "http_" + (resp.mode ?? "bridge"),
                            raw);
                        ExecuteParsedResult(parsed);
                    }
                    else
                    {
                        // Seamless offline fallback when bridge is offline (still within same valid safetyEpoch)
                        ExecuteParsedResult(ParseTextOffline(raw, minConfidence));
                    }
                });
                return;
            }

            ExecuteParsedResult(quickPreview);
        }

        /// <summary>
        /// Synchronous offline parse + execution (handy for PlayMode tests and instant UI buttons).
        /// </summary>
        public CommandResult SubmitTextCommandImmediate(string text, bool bypassHalfDuplex = false)
        {
            VoiceParseResult parsed = ParseTextOffline(text, minConfidence);
            if (parsed.Accepted && parsed.Intent == "dung_lai")
            {
                safetyEpoch++;
                return ExecuteParsedResult(parsed);
            }
            if (!bypassHalfDuplex && speechFeedback != null && speechFeedback.IsSpeaking)
            {
                parsed.Accepted = false;
                parsed.Note = "half_duplex_muted";
                LastResult = parsed;
                LastExecutionResult = CommandResult.Busy;
                OnCommandProcessed?.Invoke(parsed, CommandResult.Busy, "Đang khóa mic bán song công (robot đang nói).");
                return CommandResult.Busy;
            }
            return ExecuteParsedResult(parsed);
        }

        public CommandResult ExecuteParsedResult(VoiceParseResult parsed)
        {
            LastResult = parsed;

            if (!parsed.Accepted)
            {
                string rejectMsg = parsed.Intent == "nhieu_nen"
                    ? "Phát hiện nhiễu nền / câu ngoài miền lệnh — bỏ qua an toàn."
                    : parsed.Note.StartsWith("invalid_pair:", StringComparison.Ordinal)
                        ? $"Từ chối: cặp hình-màu không tồn tại ({ShapeVi(parsed.Shape)} + {ColorVi(parsed.Color)})."
                        : parsed.Note == "missing_target"
                            ? "Từ chối: chưa nêu rõ hình dạng hoặc màu sắc khối cần gắp."
                            : $"Từ chối lệnh (độ tin cậy {parsed.IntentConfidence:F2} < {minConfidence:F2}).";

                LastExecutionResult = CommandResult.Invalid;
                if (parsed.Intent != "nhieu_nen")
                    speechFeedback?.SpeakWarning(rejectMsg);
                OnCommandProcessed?.Invoke(parsed, CommandResult.Invalid, rejectMsg);
                return CommandResult.Invalid;
            }

            if (machine == null || !machine.IsConfigured)
            {
                LastExecutionResult = CommandResult.NotReady;
                speechFeedback?.SpeakWarning("Bộ điều khiển robot chưa sẵn sàng.");
                OnCommandProcessed?.Invoke(parsed, CommandResult.NotReady, "Robot chưa sẵn sàng.");
                return CommandResult.NotReady;
            }

            CommandResult exec;
            string reply;

            switch (parsed.Intent)
            {
                case "dung_lai":
                    exec = machine.TriggerEStop();
                    reply = exec == CommandResult.Accepted
                        ? "Đã kích hoạt DỪNG KHẨN CẤP (E-STOP)."
                        : "Robot đã ở trạng thái DỪNG KHẨN CẤP.";
                    speechFeedback?.SpeakEStop(reply);
                    break;

                case "phan_loai":
                    exec = machine.StartSortAll();
                    reply = FormatExecReply(exec, "Bắt đầu phân loại tất cả khối trên khay.");
                    SpeakForResult(exec, reply);
                    break;

                case "ve_goc":
                    exec = machine.GoHome();
                    reply = FormatExecReply(exec, "Đang đưa cánh tay về vị trí gốc HOME.");
                    SpeakForResult(exec, reply);
                    break;

                case "gap_vat":
                    exec = ExecutePickWithOptionalPartialMatch(parsed.Shape, parsed.Color, out string pickedDesc);
                    reply = FormatExecReply(exec, $"Đang gắp {pickedDesc}.");
                    SpeakForResult(exec, reply);
                    break;

                case "sang_trai":
                    exec = StepSingleJointUart(0, -DirectBaseStepDeg);
                    reply = FormatExecReply(exec, "Đang quay đế sang trái.");
                    SpeakForResult(exec, reply);
                    break;

                case "sang_phai":
                    exec = StepSingleJointUart(0, +DirectBaseStepDeg);
                    reply = FormatExecReply(exec, "Đang quay đế sang phải.");
                    SpeakForResult(exec, reply);
                    break;

                case "nang_len":
                    exec = StepCartesianOrJoint(deltaY: +DirectCartesianStepMeters, deltaR: 0f, fallbackJ2: +10, fallbackJ3: -5);
                    reply = FormatExecReply(exec, "Đang nâng tay lên.");
                    SpeakForResult(exec, reply);
                    break;

                case "ha_xuong":
                    exec = StepCartesianOrJoint(deltaY: -DirectCartesianStepMeters, deltaR: 0f, fallbackJ2: -10, fallbackJ3: +5);
                    reply = FormatExecReply(exec, "Đang hạ tay xuống.");
                    SpeakForResult(exec, reply);
                    break;

                case "vuon_ra":
                    exec = StepCartesianOrJoint(deltaY: 0f, deltaR: +DirectCartesianStepMeters, fallbackJ2: -8, fallbackJ3: +10);
                    reply = FormatExecReply(exec, "Đang vươn tay ra trước.");
                    SpeakForResult(exec, reply);
                    break;

                case "thu_lai":
                    exec = StepCartesianOrJoint(deltaY: 0f, deltaR: -DirectCartesianStepMeters, fallbackJ2: +8, fallbackJ3: -10);
                    reply = FormatExecReply(exec, "Đang thu tay lại.");
                    SpeakForResult(exec, reply);
                    break;

                case "mo_kep":
                    exec = SetGripperUart(open: true);
                    reply = FormatExecReply(exec, "Đã mở ngàm kẹp.");
                    SpeakForResult(exec, reply);
                    break;

                case "dong_kep":
                    exec = SetGripperUart(open: false);
                    reply = FormatExecReply(exec, "Đã đóng ngàm kẹp.");
                    SpeakForResult(exec, reply);
                    break;

                default:
                    exec = CommandResult.Invalid;
                    reply = "Lệnh không được hỗ trợ.";
                    speechFeedback?.SpeakWarning(reply);
                    break;
            }

            LastExecutionResult = exec;
            OnCommandProcessed?.Invoke(parsed, exec, reply);
            return exec;
        }

        private CommandResult ExecutePickWithOptionalPartialMatch(string shape, string color, out string description)
        {
            if (shape != "none" && color != "none")
            {
                description = $"{ShapeVi(shape)} màu {ColorVi(color)}";
                return machine.ExecutePickBlock(shape, color);
            }

            // Single-attribute match (spec section 3.3 #4): pick eligible block closest to tray center
            BlockEntity best = null;
            float bestDist = float.MaxValue;
            Vector3 trayWorld = RobotConfig.DrawingToWorld(RobotConfig.TrayCm, RobotConfig.TrayFloor);

            foreach (BlockEntity block in machine.Spawner.Blocks)
            {
                if (block == null || !block.isActiveAndEnabled || block.IsHeld) continue;
                if (!machine.Spawner.InTray(block.transform.position)) continue;
                if (shape != "none" && RobotConfig.ShapeId(block.Shape) != shape) continue;
                if (color != "none" && RobotConfig.ColorId(block.Color) != color) continue;

                float dist = Vector2.Distance(
                    new Vector2(block.transform.position.x, block.transform.position.z),
                    new Vector2(trayWorld.x, trayWorld.z));
                if (dist < bestDist)
                {
                    bestDist = dist;
                    best = block;
                }
            }

            if (best == null)
            {
                description = shape != "none" ? ShapeVi(shape) : $"khối màu {ColorVi(color)}";
                return machine.Safety != SafetyState.Armed ? CommandResult.Locked : CommandResult.NotFound;
            }

            description = $"{ShapeVi(RobotConfig.ShapeId(best.Shape))} màu {ColorVi(RobotConfig.ColorId(best.Color))}";
            return machine.ExecutePickBlock(best.Shape, best.Color);
        }

        private CommandResult StepSingleJointUart(int jointIndex, int deltaServoDeg)
        {
            if (machine.Safety != SafetyState.Armed) return CommandResult.Locked;
            if (machine.IsBusy) return CommandResult.Busy;

            int[] raw = GetCurrentOrVisualServoAngles();
            raw[jointIndex] = Mathf.Clamp(raw[jointIndex] + deltaServoDeg, 0, 180);
            return SendAllServosUart(raw);
        }

        private CommandResult StepCartesianOrJoint(float deltaY, float deltaR, int fallbackJ2, int fallbackJ3)
        {
            if (machine.Safety != SafetyState.Armed) return CommandResult.Locked;
            if (machine.IsBusy) return CommandResult.Busy;

            JointPose cur = machine.Arm.Pose;
            Vector3 tcp = Kinematics6DOF.Forward(cur);
            Vector3 offset = tcp - RobotConfig.BaseWorld;
            Vector2 horiz = new Vector2(offset.x, offset.z);
            float r = horiz.magnitude;
            Vector2 dir = r > 0.001f ? horiz / r : Vector2.up;

            float nextR = Mathf.Clamp(r + deltaR, RobotConfig.RMin + 0.005f, RobotConfig.RMax - 0.005f);
            float nextY = Mathf.Clamp(tcp.y + deltaY, 0.018f, 0.28f);
            Vector3 target = new Vector3(
                RobotConfig.BaseWorld.x + dir.x * nextR,
                nextY,
                RobotConfig.BaseWorld.z + dir.y * nextR);

            if (Kinematics6DOF.SolveDown(target, cur.J4, cur.J6, out JointPose solved) == IkFailure.None)
            {
                var raw = new int[6];
                for (int i = 0; i < 6; i++) raw[i] = RobotConfig.JointToServo(i, solved[i]);
                return SendAllServosUart(raw);
            }

            // Fallback to safe joint increment if current pose is outside downward-IK envelope
            int[] angles = GetCurrentOrVisualServoAngles();
            angles[1] = Mathf.Clamp(angles[1] + fallbackJ2, 5, 155);
            angles[2] = Mathf.Clamp(angles[2] + fallbackJ3, 10, 170);
            return SendAllServosUart(angles);
        }

        private CommandResult SetGripperUart(bool open)
        {
            if (machine.Safety != SafetyState.Armed) return CommandResult.Locked;
            if (machine.IsBusy) return CommandResult.Busy;

            int[] raw = GetCurrentOrVisualServoAngles();
            raw[5] = RobotConfig.JointToServo(5, open ? RobotConfig.OpenGripper : RobotConfig.ClosedGripper);
            if (open && machine.Arm != null && machine.Spawner != null)
                machine.Arm.ReleaseGrip(machine.Spawner.BlocksRoot);
            return SendAllServosUart(raw);
        }

        private int[] GetCurrentOrVisualServoAngles()
        {
            Stm32Snapshot snap = machine.ProtocolSnapshot();
            var raw = new int[6];
            for (int i = 0; i < 6; i++)
                raw[i] = snap.PwmEnabled(i) ? snap.Current[i] : RobotConfig.JointToServo(i, machine.Arm.Pose[i]);
            return raw;
        }

        private CommandResult SendAllServosUart(int[] raw)
        {
            string cmd = FormattableString.Invariant(
                $"ALL {raw[0]} {raw[1]} {raw[2]} {raw[3]} {raw[4]} {raw[5]}\n");
            return machine.SubmitUart(Encoding.ASCII.GetBytes(cmd));
        }

        private void SpeakForResult(CommandResult result, string text)
        {
            if (speechFeedback == null) return;
            if (result == CommandResult.Accepted) speechFeedback.SpeakConfirm(text);
            else speechFeedback.SpeakWarning(text);
        }

        private static string FormatExecReply(CommandResult result, string onAccepted) => result switch
        {
            CommandResult.Accepted => onAccepted,
            CommandResult.Locked => "Robot chưa ARM hoặc đang E-STOP. Vui lòng bấm ARM trước.",
            CommandResult.Busy => "Robot đang bận thực hiện chu trình khác.",
            CommandResult.NotFound => "Không tìm thấy khối phù hợp trên khay.",
            CommandResult.Unreachable => "Vị trí khối vượt giới hạn tầm với cơ khí.",
            CommandResult.Invalid => "Lệnh hoặc cặp hình-màu không hợp lệ.",
            _ => $"Không thể thực hiện lệnh ({result})."
        };

        public static string ShapeVi(string shape) => shape switch
        {
            "vuong" => "khối vuông",
            "tam_giac" => "tam giác",
            "chu_nhat" => "chữ nhật",
            "tru_tron" => "trụ tròn",
            _ => shape ?? "không rõ"
        };

        public static string ColorVi(string color) => color switch
        {
            "do" => "đỏ",
            "vang" => "vàng",
            "xanh_la" => "xanh lá",
            "xanh_duong" => "xanh dương",
            "trang" => "trắng",
            _ => color ?? "không rõ"
        };
    }
}
