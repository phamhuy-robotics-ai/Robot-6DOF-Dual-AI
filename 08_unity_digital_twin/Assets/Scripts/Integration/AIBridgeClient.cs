using System;
using System.Collections.Concurrent;
using System.Globalization;
using System.Net.Http;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;

namespace HuyRobotics.Sim
{
    [Serializable]
    public sealed class BridgeVisionHealth
    {
        public bool loaded;
        public string mode;
        public bool fallback;
        public string model;
        public bool postprocess_loaded;
        public int[] input_size;
        public float threshold;
    }

    [Serializable]
    public sealed class BridgeVoiceHealth
    {
        public bool loaded;
        public string mode;
        public bool fallback;
        public string model;
        public int sample_rate;
        public float duration_sec;
        public float min_confidence;
        public int intents_count;
    }

    [Serializable]
    public sealed class BridgeHealthResponse
    {
        public bool ok;
        public string bridge_version;
        public long timestamp_ms;
        public BridgeVisionHealth vision;
        public BridgeVoiceHealth voice;
    }

    [Serializable]
    public sealed class VisionTimingMs
    {
        public float preprocess_ms;
        public float model_ms;
        public float decode_ms;
        public float color_grip_ms;
        public float total_ms;
    }

    [Serializable]
    public sealed class VisionObjectDto
    {
        public int id;
        public string shape;
        public float score;
        public float conf;
        public string color;
        public float color_fraction;
        public bool valid_pair;
        public int target_bin;
        public int[] grip_pixel;
        public int[] center_px;
        public int[] box;
        public int[] bbox_px;
        public bool ambiguous;
        public float[] table_cm;
    }

    [Serializable]
    public sealed class VisionInferResponse
    {
        public bool ok;
        public string mode;
        public int frame_id;
        public long timestamp_ms;
        public int[] frame_size;
        public int object_count;
        public VisionObjectDto[] objects;
        public VisionTimingMs timing_ms;
        public string error;
        public string message;
    }

    [Serializable]
    public sealed class VoiceConfidenceDto
    {
        public float intent;
        public float shape;
        public float color;
    }

    [Serializable]
    public sealed class VoiceTimingMs
    {
        public float dsp_ms;
        public float model_ms;
    }

    [Serializable]
    public sealed class VoiceInferResponse
    {
        public bool ok;
        public string request_id;
        public long timestamp_ms;
        public string mode;
        public bool accepted;
        public string intent;
        public string shape;
        public string color;
        public int target_bin;
        public VoiceConfidenceDto confidence;
        public string note;
        public VoiceTimingMs timing_ms;
        public string error;
        public string message;
    }

    /// <summary>
    /// Non-blocking HTTP JSON client for bridge/unity_ai_bridge.py (127.0.0.1:8765).
    /// Marshals all responses back to Unity main thread and degrades cleanly without Console spam when offline.
    /// </summary>
    public sealed class AIBridgeClient : MonoBehaviour
    {
        [SerializeField] private string baseUrl = "http://127.0.0.1:8765";
        [SerializeField] private float requestTimeoutSec = 1.8f;

        private readonly ConcurrentQueue<Action> mainThreadQueue = new ConcurrentQueue<Action>();
        private HttpClient http;
        private CancellationTokenSource lifecycleCts;
        private int visionInFlight;
        private int healthInFlight;

        public string BaseUrl
        {
            get => baseUrl;
            set => baseUrl = string.IsNullOrWhiteSpace(value) ? "http://127.0.0.1:8765" : value.Trim().TrimEnd('/');
        }

        public bool IsConnected { get; private set; }
        public bool VisionModelLoaded { get; private set; }
        public bool VoiceModelLoaded { get; private set; }
        public string VisionMode { get; private set; } = "offline";
        public string VoiceMode { get; private set; } = "offline";
        public string LastStatusMessage { get; private set; } = "Bridge: Offline";
        public long LastHealthTimestampMs { get; private set; }
        public float LastVisionLatencyMs { get; private set; }
        public bool IsVisionBusy => Volatile.Read(ref visionInFlight) != 0;

        public event Action<bool, string> OnConnectionStateChanged;

        private void OnEnable()
        {
            lifecycleCts = new CancellationTokenSource();
            http = new HttpClient
            {
                Timeout = TimeSpan.FromSeconds(Mathf.Clamp(requestTimeoutSec, 0.5f, 10f))
            };
        }

        private void OnDisable()
        {
            lifecycleCts?.Cancel();
            lifecycleCts?.Dispose();
            lifecycleCts = null;
            http?.Dispose();
            http = null;
            Interlocked.Exchange(ref visionInFlight, 0);
            Interlocked.Exchange(ref healthInFlight, 0);
        }

        private void Update()
        {
            int budget = 16;
            while (budget-- > 0 && mainThreadQueue.TryDequeue(out Action work))
                work?.Invoke();
        }

        public void CheckHealth(Action<BridgeHealthResponse, string> onComplete = null)
        {
            if (http == null || lifecycleCts == null)
            {
                onComplete?.Invoke(null, "client_not_ready");
                return;
            }
            if (Interlocked.CompareExchange(ref healthInFlight, 1, 0) != 0)
            {
                onComplete?.Invoke(null, "health_in_flight");
                return;
            }

            string url = BaseUrl + "/health";
            CancellationToken ct = lifecycleCts.Token;
            Task.Run(async () =>
            {
                BridgeHealthResponse parsed = null;
                string err = null;
                try
                {
                    using HttpResponseMessage resp = await http.GetAsync(url, ct).ConfigureAwait(false);
                    string body = await resp.Content.ReadAsStringAsync().ConfigureAwait(false);
                    if (!resp.IsSuccessStatusCode)
                    {
                        err = $"HTTP {(int)resp.StatusCode}";
                    }
                    else
                    {
                        parsed = JsonUtility.FromJson<BridgeHealthResponse>(body);
                        if (parsed == null || !parsed.ok) err = "invalid_health_json";
                    }
                }
                catch (Exception ex)
                {
                    err = ex.GetType().Name;
                }
                finally
                {
                    Interlocked.Exchange(ref healthInFlight, 0);
                }

                mainThreadQueue.Enqueue(() =>
                {
                    bool wasConnected = IsConnected;
                    if (parsed != null && parsed.ok)
                    {
                        IsConnected = true;
                        LastHealthTimestampMs = parsed.timestamp_ms;
                        VisionModelLoaded = parsed.vision != null && parsed.vision.loaded;
                        VoiceModelLoaded = parsed.voice != null && parsed.voice.loaded;
                        VisionMode = parsed.vision != null && !string.IsNullOrEmpty(parsed.vision.mode) ? parsed.vision.mode : "unknown";
                        VoiceMode = parsed.voice != null && !string.IsNullOrEmpty(parsed.voice.mode) ? parsed.voice.mode : "unknown";
                        LastStatusMessage = $"Bridge ON ({VisionMode} | {VoiceMode})";
                    }
                    else
                    {
                        IsConnected = false;
                        VisionModelLoaded = false;
                        VoiceModelLoaded = false;
                        VisionMode = "offline";
                        VoiceMode = "offline";
                        LastStatusMessage = $"Bridge OFF ({err})";
                    }

                    if (wasConnected != IsConnected)
                        OnConnectionStateChanged?.Invoke(IsConnected, LastStatusMessage);
                    onComplete?.Invoke(parsed, err);
                });
            }, ct);
        }

        public bool InferVisionPng(
            byte[] pngBytes,
            int frameId,
            Vector2[] calibPx4,
            float threshold,
            float colorMin,
            Action<VisionInferResponse, string> onComplete)
        {
            if (http == null || lifecycleCts == null || pngBytes == null || pngBytes.Length == 0)
            {
                onComplete?.Invoke(null, "client_not_ready");
                return false;
            }
            if (Interlocked.CompareExchange(ref visionInFlight, 1, 0) != 0)
                return false;

            string b64 = Convert.ToBase64String(pngBytes);
            string json = BuildVisionRequestJson(b64, frameId, calibPx4, threshold, colorMin);
            string url = BaseUrl + "/vision/infer";
            CancellationToken ct = lifecycleCts.Token;

            Task.Run(async () =>
            {
                VisionInferResponse parsed = null;
                string err = null;
                var sw = System.Diagnostics.Stopwatch.StartNew();
                try
                {
                    using var content = new StringContent(json, Encoding.UTF8, "application/json");
                    using HttpResponseMessage resp = await http.PostAsync(url, content, ct).ConfigureAwait(false);
                    string body = await resp.Content.ReadAsStringAsync().ConfigureAwait(false);
                    if (!resp.IsSuccessStatusCode)
                    {
                        err = $"HTTP {(int)resp.StatusCode}";
                    }
                    else
                    {
                        parsed = JsonUtility.FromJson<VisionInferResponse>(body);
                        if (parsed == null || !parsed.ok) err = parsed?.message ?? "invalid_vision_response";
                    }
                }
                catch (Exception ex)
                {
                    err = ex.GetType().Name;
                }
                finally
                {
                    sw.Stop();
                    Interlocked.Exchange(ref visionInFlight, 0);
                }

                float elapsedMs = (float)sw.Elapsed.TotalMilliseconds;
                mainThreadQueue.Enqueue(() =>
                {
                    bool wasConnected = IsConnected;
                    if (parsed != null && parsed.ok)
                    {
                        IsConnected = true;
                        LastVisionLatencyMs = elapsedMs;
                        VisionMode = string.IsNullOrEmpty(parsed.mode) ? "onnx" : parsed.mode;
                        LastStatusMessage = $"Bridge ON ({VisionMode}, {elapsedMs:F0} ms)";
                    }
                    else
                    {
                        IsConnected = false;
                        LastStatusMessage = $"Bridge OFF ({err})";
                    }

                    if (wasConnected != IsConnected)
                        OnConnectionStateChanged?.Invoke(IsConnected, LastStatusMessage);
                    onComplete?.Invoke(parsed, err);
                });
            }, ct);
            return true;
        }

        public void InferVoiceText(string text, float minConf, string requestId, Action<VoiceInferResponse, string> onComplete)
        {
            if (http == null || lifecycleCts == null)
            {
                onComplete?.Invoke(null, "client_not_ready");
                return;
            }

            string json = BuildVoiceTextRequestJson(text ?? string.Empty, minConf, requestId ?? "u_voice");
            string url = BaseUrl + "/voice/infer";
            CancellationToken ct = lifecycleCts.Token;

            Task.Run(async () =>
            {
                VoiceInferResponse parsed = null;
                string err = null;
                try
                {
                    using var content = new StringContent(json, Encoding.UTF8, "application/json");
                    using HttpResponseMessage resp = await http.PostAsync(url, content, ct).ConfigureAwait(false);
                    string body = await resp.Content.ReadAsStringAsync().ConfigureAwait(false);
                    if (!resp.IsSuccessStatusCode)
                    {
                        err = $"HTTP {(int)resp.StatusCode}";
                    }
                    else
                    {
                        parsed = JsonUtility.FromJson<VoiceInferResponse>(body);
                        if (parsed == null || !parsed.ok) err = parsed?.message ?? "invalid_voice_response";
                    }
                }
                catch (Exception ex)
                {
                    err = ex.GetType().Name;
                }

                mainThreadQueue.Enqueue(() =>
                {
                    bool wasConnected = IsConnected;
                    if (parsed != null && parsed.ok)
                    {
                        IsConnected = true;
                        VoiceMode = string.IsNullOrEmpty(parsed.mode) ? "rule_fallback" : parsed.mode;
                    }
                    else
                    {
                        IsConnected = false;
                        LastStatusMessage = $"Bridge OFF ({err})";
                    }
                    if (wasConnected != IsConnected)
                        OnConnectionStateChanged?.Invoke(IsConnected, LastStatusMessage);
                    onComplete?.Invoke(parsed, err);
                });
            }, ct);
        }

        private static string BuildVisionRequestJson(
            string pngB64, int frameId, Vector2[] calibPx4, float threshold, float colorMin)
        {
            var sb = new StringBuilder(pngB64.Length + 320);
            long nowMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
            sb.Append("{\"frame_id\":").Append(frameId);
            sb.Append(",\"width\":320,\"height\":240,\"encoding\":\"png_base64\",\"flip180\":false");
            sb.Append(",\"threshold\":").Append(threshold.ToString("0.###", CultureInfo.InvariantCulture));
            sb.Append(",\"color_min\":").Append(colorMin.ToString("0.###", CultureInfo.InvariantCulture));
            sb.Append(",\"timestamp_ms\":").Append(nowMs);
            sb.Append(",\"image_b64\":\"").Append(pngB64).Append('"');
            if (calibPx4 != null && calibPx4.Length == 4)
            {
                sb.Append(",\"calib_px\":{");
                for (int i = 0; i < 4; i++)
                {
                    if (i > 0) sb.Append(',');
                    sb.Append("\"C").Append(i + 1).Append("\":[")
                      .Append(calibPx4[i].x.ToString("0.##", CultureInfo.InvariantCulture)).Append(',')
                      .Append(calibPx4[i].y.ToString("0.##", CultureInfo.InvariantCulture)).Append(']');
                }
                sb.Append('}');
            }
            sb.Append('}');
            return sb.ToString();
        }

        private static string BuildVoiceTextRequestJson(string text, float minConf, string requestId)
        {
            var sb = new StringBuilder(256);
            sb.Append("{\"request_id\":\"").Append(EscapeJson(requestId)).Append('"');
            sb.Append(",\"input_type\":\"text\"");
            sb.Append(",\"text\":\"").Append(EscapeJson(text)).Append('"');
            sb.Append(",\"min_conf\":").Append(minConf.ToString("0.###", CultureInfo.InvariantCulture));
            sb.Append('}');
            return sb.ToString();
        }

        private static string EscapeJson(string s)
        {
            if (string.IsNullOrEmpty(s)) return string.Empty;
            var sb = new StringBuilder(s.Length + 8);
            foreach (char c in s)
            {
                switch (c)
                {
                    case '"': sb.Append("\\\""); break;
                    case '\\': sb.Append("\\\\"); break;
                    case '\n': sb.Append("\\n"); break;
                    case '\r': sb.Append("\\r"); break;
                    case '\t': sb.Append("\\t"); break;
                    default:
                        if (c < 32) sb.Append("\\u").Append(((int)c).ToString("x4"));
                        else sb.Append(c);
                        break;
                }
            }
            return sb.ToString();
        }

        /// <summary>
        /// Pure C# 8x8 DLT Homography mapping 4 pixel markers C1..C4 to table cm coordinates.
        /// Matches RobotConfig.MarkersCm = [(20.5,49.5), (39.5,49.5), (20.5,38.5), (39.5,38.5)].
        /// </summary>
        public static bool TryComputeHomography(Vector2[] srcPx4, out double[] h3x3)
        {
            h3x3 = null;
            if (srcPx4 == null || srcPx4.Length != 4) return false;

            float quadArea = 0.5f * Mathf.Abs(
                (srcPx4[1].x - srcPx4[0].x) * (srcPx4[2].y - srcPx4[0].y) -
                (srcPx4[2].x - srcPx4[0].x) * (srcPx4[1].y - srcPx4[0].y)) +
                0.5f * Mathf.Abs(
                (srcPx4[2].x - srcPx4[3].x) * (srcPx4[1].y - srcPx4[3].y) -
                (srcPx4[1].x - srcPx4[3].x) * (srcPx4[2].y - srcPx4[3].y));
            if (quadArea < 25f) return false;

            var a = new double[8, 9];
            for (int i = 0; i < 4; i++)
            {
                double x = srcPx4[i].x;
                double y = srcPx4[i].y;
                double u = RobotConfig.MarkersCm[i].x;
                double v = RobotConfig.MarkersCm[i].y;

                int r0 = i * 2;
                a[r0, 0] = x; a[r0, 1] = y; a[r0, 2] = 1.0;
                a[r0, 6] = -u * x; a[r0, 7] = -u * y; a[r0, 8] = u;

                int r1 = r0 + 1;
                a[r1, 3] = x; a[r1, 4] = y; a[r1, 5] = 1.0;
                a[r1, 6] = -v * x; a[r1, 7] = -v * y; a[r1, 8] = v;
            }

            // Gaussian elimination with partial pivoting
            for (int col = 0; col < 8; col++)
            {
                int pivot = col;
                double maxVal = Math.Abs(a[col, col]);
                for (int row = col + 1; row < 8; row++)
                {
                    double v = Math.Abs(a[row, col]);
                    if (v > maxVal) { maxVal = v; pivot = row; }
                }
                if (maxVal < 1e-10) return false;

                if (pivot != col)
                {
                    for (int k = col; k < 9; k++)
                    {
                        double tmp = a[col, k];
                        a[col, k] = a[pivot, k];
                        a[pivot, k] = tmp;
                    }
                }

                double div = a[col, col];
                for (int k = col; k < 9; k++) a[col, k] /= div;

                for (int row = 0; row < 8; row++)
                {
                    if (row == col) continue;
                    double factor = a[row, col];
                    if (Math.Abs(factor) < 1e-12) continue;
                    for (int k = col; k < 9; k++) a[row, k] -= factor * a[col, k];
                }
            }

            h3x3 = new[]
            {
                a[0, 8], a[1, 8], a[2, 8],
                a[3, 8], a[4, 8], a[5, 8],
                a[6, 8], a[7, 8], 1.0
            };
            return true;
        }

        public static bool TryApplyHomography(double[] h3x3, Vector2 pixel, out Vector2 tableCm)
        {
            tableCm = Vector2.zero;
            if (h3x3 == null || h3x3.Length != 9) return false;
            double w = h3x3[6] * pixel.x + h3x3[7] * pixel.y + h3x3[8];
            if (Math.Abs(w) < 1e-9) return false;
            double x = (h3x3[0] * pixel.x + h3x3[1] * pixel.y + h3x3[2]) / w;
            double y = (h3x3[3] * pixel.x + h3x3[4] * pixel.y + h3x3[5]) / w;
            tableCm = new Vector2((float)Math.Round(x, 2), (float)Math.Round(y, 2));
            return true;
        }
    }
}
