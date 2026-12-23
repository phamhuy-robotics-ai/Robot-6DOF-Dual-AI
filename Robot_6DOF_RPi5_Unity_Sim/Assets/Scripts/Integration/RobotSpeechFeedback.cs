using System;
using System.Diagnostics;
using System.Threading.Tasks;
using UnityEngine;

namespace HuyRobotics.Sim
{
    /// <summary>
    /// Simulates MAX98357A + 4-Ohm 3W speaker feedback with procedural AudioClips,
    /// optional non-blocking Windows SAPI Vietnamese TTS, HUD subtitle stream, and
    /// half-duplex microphone mute lock while the robot is speaking.
    /// </summary>
    public sealed class RobotSpeechFeedback : MonoBehaviour
    {
        [SerializeField] private bool enableProceduralAudio = true;
        [SerializeField] private bool enableWindowsTts = true;
        [SerializeField, Range(0f, 1f)] private float volume = 0.45f;

        private AudioSource audioSource;
        private AudioClip confirmClip;
        private AudioClip warningClip;
        private AudioClip estopClip;

        private float muteUntilUnscaledTime;
        private bool wasSpeaking;

        public bool EnableWindowsTts
        {
            get => enableWindowsTts;
            set => enableWindowsTts = value;
        }

        public bool IsSpeaking => Time.unscaledTime < muteUntilUnscaledTime;
        public string CurrentSubtitle { get; private set; } = "Sẵn sàng nhận lệnh giọng nói tiếng Việt (13 lệnh).";
        public bool LastSubtitleIsError { get; private set; }

        public event Action<string, bool> OnSubtitleChanged;
        public event Action<bool> OnSpeakingStateChanged;

        private void Awake()
        {
            EnsureAudio();
        }

        private void OnDestroy()
        {
            if (confirmClip != null) Destroy(confirmClip);
            if (warningClip != null) Destroy(warningClip);
            if (estopClip != null) Destroy(estopClip);
        }

        private void Update()
        {
            bool speakingNow = IsSpeaking;
            if (speakingNow != wasSpeaking)
            {
                wasSpeaking = speakingNow;
                OnSpeakingStateChanged?.Invoke(speakingNow);
            }
        }

        private void EnsureAudio()
        {
            if (audioSource == null)
            {
                audioSource = GetComponent<AudioSource>();
                if (audioSource == null) audioSource = gameObject.AddComponent<AudioSource>();
                audioSource.playOnAwake = false;
                audioSource.spatialBlend = 0f;
                audioSource.volume = volume;
            }

            if (confirmClip == null)
                confirmClip = BuildToneClip("MAX98357A_Confirm", new[] { (587f, 0.09f), (880f, 0.13f) });
            if (warningClip == null)
                warningClip = BuildToneClip("MAX98357A_Warning", new[] { (440f, 0.11f), (280f, 0.16f) });
            if (estopClip == null)
                estopClip = BuildToneClip("MAX98357A_EStop", new[] { (780f, 0.09f), (0f, 0.04f), (780f, 0.09f), (0f, 0.04f), (780f, 0.10f) });
        }

        public void SpeakConfirm(string vietnameseText, float minMuteSec = 0.85f)
        {
            EmitFeedback(vietnameseText, isError: false, confirmClip, minMuteSec);
        }

        public void SpeakWarning(string vietnameseText, float minMuteSec = 0.95f)
        {
            EmitFeedback(vietnameseText, isError: true, warningClip, minMuteSec);
        }

        public void SpeakEStop(string vietnameseText)
        {
            EmitFeedback(vietnameseText, isError: true, estopClip, 1.0f);
        }

        public void ForceStopSpeech()
        {
            muteUntilUnscaledTime = 0f;
            if (audioSource != null && audioSource.isPlaying) audioSource.Stop();
            if (wasSpeaking)
            {
                wasSpeaking = false;
                OnSpeakingStateChanged?.Invoke(false);
            }
        }

        private void EmitFeedback(string text, bool isError, AudioClip clip, float minMuteSec)
        {
            EnsureAudio();
            CurrentSubtitle = string.IsNullOrWhiteSpace(text) ? "..." : text.Trim();
            LastSubtitleIsError = isError;

            float duration = Mathf.Clamp(Mathf.Max(minMuteSec, CurrentSubtitle.Length * 0.025f), 0.5f, 2.2f);
            muteUntilUnscaledTime = Time.unscaledTime + duration;
            if (!wasSpeaking)
            {
                wasSpeaking = true;
                OnSpeakingStateChanged?.Invoke(true);
            }

            if (enableProceduralAudio && !Application.isBatchMode && audioSource != null && clip != null)
            {
                audioSource.volume = volume;
                audioSource.PlayOneShot(clip);
            }

            if (enableWindowsTts && !Application.isBatchMode && Application.isPlaying)
                SpeakWindowsSapiAsync(CurrentSubtitle);

            OnSubtitleChanged?.Invoke(CurrentSubtitle, isError);
        }

        private static void SpeakWindowsSapiAsync(string text)
        {
#if UNITY_STANDALONE_WIN || UNITY_EDITOR_WIN
            string sanitized = text.Replace("'", " ").Replace("\"", " ").Replace("`", " ");
            Task.Run(() =>
            {
                try
                {
                    string psCmd =
                        "Add-Type -AssemblyName System.Speech; " +
                        "$s = New-Object System.Speech.Synthesis.SpeechSynthesizer; " +
                        "$s.Rate = 1; " +
                        $"$s.Speak('{sanitized}');";
                    var psi = new ProcessStartInfo
                    {
                        FileName = "powershell.exe",
                        Arguments = "-NoProfile -NonInteractive -WindowStyle Hidden -Command \"" + psCmd + "\"",
                        UseShellExecute = false,
                        CreateNoWindow = true,
                        RedirectStandardOutput = true,
                        RedirectStandardError = true
                    };
                    using Process p = Process.Start(psi);
                    p?.WaitForExit(3500);
                }
                catch
                {
                    // Silent fallback to procedural AudioClip + HUD subtitle if SAPI unavailable
                }
            });
#endif
        }

        private static AudioClip BuildToneClip(string clipName, (float freq, float sec)[] segments)
        {
            const int sampleRate = 16000;
            int totalSamples = 0;
            foreach (var seg in segments) totalSamples += Mathf.Max(1, Mathf.RoundToInt(seg.sec * sampleRate));

            var data = new float[totalSamples];
            int cursor = 0;
            foreach (var (freq, sec) in segments)
            {
                int count = Mathf.Max(1, Mathf.RoundToInt(sec * sampleRate));
                for (int i = 0; i < count && cursor < totalSamples; i++, cursor++)
                {
                    if (freq <= 0f)
                    {
                        data[cursor] = 0f;
                        continue;
                    }
                    float t = i / (float)sampleRate;
                    float env = Mathf.Min(1f, i / 120f) * Mathf.Min(1f, (count - 1 - i) / 160f);
                    data[cursor] = Mathf.Sin(2f * Mathf.PI * freq * t) * env * 0.35f;
                }
            }

            AudioClip clip = AudioClip.Create(clipName, totalSamples, 1, sampleRate, false);
            clip.SetData(data, 0);
            return clip;
        }
    }
}
