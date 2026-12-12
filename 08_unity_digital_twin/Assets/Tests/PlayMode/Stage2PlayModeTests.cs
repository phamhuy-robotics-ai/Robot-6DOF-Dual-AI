using System;
using System.Collections;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.TestTools;

namespace HuyRobotics.Sim.Tests
{
    public sealed class Stage2PlayModeTests
    {
        private PickPlaceStateMachine machine;
        private WristCameraController wristCam;
        private VoiceCommandRouter voiceRouter;
        private RobotSpeechFeedback speechFeedback;
        private SimulationHUDController hud;
        private OrbitCameraController orbit;
        private AIBridgeClient bridgeClient;

        [UnitySetUp]
        public IEnumerator LoadStage2Scene()
        {
            yield return SceneManager.LoadSceneAsync("MainSimulation", LoadSceneMode.Single);
            yield return null;

            machine = UnityEngine.Object.FindFirstObjectByType<PickPlaceStateMachine>();
            wristCam = UnityEngine.Object.FindFirstObjectByType<WristCameraController>();
            voiceRouter = UnityEngine.Object.FindFirstObjectByType<VoiceCommandRouter>();
            speechFeedback = UnityEngine.Object.FindFirstObjectByType<RobotSpeechFeedback>();
            hud = UnityEngine.Object.FindFirstObjectByType<SimulationHUDController>();
            orbit = UnityEngine.Object.FindFirstObjectByType<OrbitCameraController>();
            bridgeClient = UnityEngine.Object.FindFirstObjectByType<AIBridgeClient>();

            Assert.That(machine, Is.Not.Null);
            Assert.That(wristCam, Is.Not.Null);
            Assert.That(voiceRouter, Is.Not.Null);
            Assert.That(speechFeedback, Is.Not.Null);
            Assert.That(hud, Is.Not.Null);
            Assert.That(orbit, Is.Not.Null);
            Assert.That(bridgeClient, Is.Not.Null);

            speechFeedback.EnableWindowsTts = false;
            Time.timeScale = 8f;
        }

        [TearDown]
        public void ResetTime() => Time.timeScale = 1f;

        [UnityTest]
        public IEnumerator HudWristCameraAndVoiceFilterWorkEndToEnd()
        {
            Assert.That(hud.IsHudBuilt, Is.True);
            Assert.That(hud.HudCanvas, Is.Not.Null);
            Assert.That(wristCam.WristCamera, Is.Not.Null);
            Assert.That(wristCam.WristCamera.fieldOfView, Is.EqualTo(41.4f).Within(0.01f));
            Assert.That(wristCam.DisplayTexture.width, Is.EqualTo(320));
            Assert.That(wristCam.DisplayTexture.height, Is.EqualTo(240));

            orbit.ApplyPreset(CameraViewPreset.TopDown);
            orbit.ApplyPreset(CameraViewPreset.TrayCloseUp);
            orbit.ApplyPreset(CameraViewPreset.WristOv5647);
            orbit.ApplyPreset(CameraViewPreset.Overview);

            Assert.That(machine.ArmSystem(), Is.EqualTo(CommandResult.Accepted));

            CommandResult noiseRes = voiceRouter.SubmitTextCommandImmediate("Một hai ba bốn năm sáu", bypassHalfDuplex: true);
            Assert.That(noiseRes, Is.EqualTo(CommandResult.Invalid));
            Assert.That(voiceRouter.LastResult.Intent, Is.EqualTo("nhieu_nen"));
            Assert.That(voiceRouter.LastResult.Accepted, Is.False);
            Assert.That(machine.IsBusy, Is.False);

            CommandResult badPair = voiceRouter.SubmitTextCommandImmediate("Gắp khối vuông màu xanh dương", bypassHalfDuplex: true);
            Assert.That(badPair, Is.EqualTo(CommandResult.Invalid));
            Assert.That(voiceRouter.LastResult.Note, Is.EqualTo("invalid_pair:vuong+xanh_duong"));
            Assert.That(machine.IsBusy, Is.False);

            Assert.That(speechFeedback.IsSpeaking, Is.True);
            CommandResult mutedRes = voiceRouter.SubmitTextCommandImmediate("Quay sang trái", bypassHalfDuplex: false);
            Assert.That(mutedRes, Is.EqualTo(CommandResult.Busy));
            Assert.That(voiceRouter.LastResult.Note, Is.EqualTo("half_duplex_muted"));

            CommandResult estopRes = voiceRouter.SubmitTextCommandImmediate("Robot dừng lại", bypassHalfDuplex: false);
            Assert.That(estopRes, Is.EqualTo(CommandResult.Accepted));
            Assert.That(machine.State, Is.EqualTo(PickPlaceState.EmergencyStopped));

            Assert.That(machine.ReleaseEStop(), Is.EqualTo(CommandResult.Accepted));
            Assert.That(machine.ArmSystem(), Is.EqualTo(CommandResult.Accepted));
            speechFeedback.ForceStopSpeech();

            CommandResult leftRes = voiceRouter.SubmitTextCommandImmediate("Quay sang trái", bypassHalfDuplex: true);
            Assert.That(leftRes, Is.EqualTo(CommandResult.Accepted));
            yield return new WaitForSeconds(0.25f);
            Assert.That(machine.ProtocolSnapshot().Current[0], Is.LessThan(90));

            CommandResult pickRes = voiceRouter.SubmitTextCommandImmediate("Gắp khối vuông màu đỏ", bypassHalfDuplex: true);
            Assert.That(pickRes, Is.EqualTo(CommandResult.Accepted));

            float end = Time.realtimeSinceStartup + 25f;
            while (machine.IsBusy && Time.realtimeSinceStartup < end)
                yield return null;

            Assert.That(machine.IsBusy, Is.False, "Voice pick job timed out");
            Assert.That(machine.Bins[0].Correct, Is.EqualTo(1));

            Vector3 inspectPos = RobotConfig.DrawingToWorld(new Vector2(30f, 41.5f), 0.195f);
            Assert.That(Kinematics6DOF.SolveDown(inspectPos, 0f, RobotConfig.OpenGripper, out JointPose inspectPose), Is.EqualTo(IkFailure.None));
            machine.Arm.ApplyPose(inspectPose);
            wristCam.CaptureAndProcessFrame();
            Assert.That(wristCam.Detections.Count, Is.GreaterThanOrEqualTo(5), "Expected OV5647 offline vision to detect blocks in tray");
        }

        /// <summary>
        /// QA Blocker regression: An in-flight async HTTP /voice/infer ("Phân loại tất cả") started before
        /// E-STOP -> Release -> ARM MUST be discarded when its response arrives late, leaving the robot idle.
        /// </summary>
        [UnityTest]
        public IEnumerator DiscardsPendingMotionAcrossEStopReleaseAndArm()
        {
            const string sortAllJson =
                "{\"ok\":true,\"request_id\":\"qa_1\",\"mode\":\"rule_fallback\",\"accepted\":true," +
                "\"intent\":\"phan_loai\",\"shape\":\"none\",\"color\":\"none\",\"target_bin\":0," +
                "\"confidence\":{\"intent\":0.98,\"shape\":0.95,\"color\":0.95},\"note\":\"ok\"}";

            using var mockServer = new HeldVoiceHttpFixture(sortAllJson);
            bridgeClient.BaseUrl = mockServer.BaseUrl;
            voiceRouter.UseLiveBridge = true;
            wristCam.UseLiveBridge = false;

            Assert.That(machine.ArmSystem(), Is.EqualTo(CommandResult.Accepted));
            int epochBefore = voiceRouter.SafetyEpoch;

            bool callbackObserved = false;
            VoiceParseResult observedResult = default;
            CommandResult observedExec = CommandResult.Accepted;
            voiceRouter.OnCommandProcessed += (res, exec, _) =>
            {
                callbackObserved = true;
                observedResult = res;
                observedExec = exec;
            };

            // 1) Send "Phân loại tất cả" over Live HTTP Bridge; mock server holds response open
            voiceRouter.SubmitTextCommand("Robot phân loại tất cả", bypassHalfDuplex: true);

            float waitStart = Time.realtimeSinceStartup + 3f;
            while (mockServer.ReceivedCount == 0 && Time.realtimeSinceStartup < waitStart)
                yield return null;
            Assert.That(mockServer.ReceivedCount, Is.EqualTo(1), "Mock HTTP server did not receive /voice/infer request");

            // 2) While HTTP request is still in-flight, execute E-STOP -> Release -> ARM
            Assert.That(machine.TriggerEStop(), Is.EqualTo(CommandResult.Accepted));
            Assert.That(machine.ReleaseEStop(), Is.EqualTo(CommandResult.Accepted));
            Assert.That(machine.ArmSystem(), Is.EqualTo(CommandResult.Accepted));
            Assert.That(voiceRouter.SafetyEpoch, Is.GreaterThan(epochBefore));

            // 3) Release delayed HTTP response ("phan_loai", conf=0.98)
            mockServer.ReleaseResponses();

            float waitReply = Time.realtimeSinceStartup + 3f;
            while (!callbackObserved && Time.realtimeSinceStartup < waitReply)
                yield return null;

            Assert.That(callbackObserved, Is.True, "Delayed HTTP callback was never processed");
            Assert.That(observedResult.Accepted, Is.False);
            Assert.That(observedResult.Note, Is.EqualTo("stale_after_safety_event"));
            Assert.That(observedExec, Is.EqualTo(CommandResult.Locked));

            // 4) Robot MUST remain completely idle with PWM off (stale command never started sorting!)
            yield return new WaitForSeconds(0.25f);
            Assert.That(machine.IsBusy, Is.False);
            Assert.That(machine.State, Is.EqualTo(PickPlaceState.Idle));
            Assert.That(machine.ProtocolSnapshot().PwmEnabled(0), Is.False);
        }

        /// <summary>
        /// QA Major regression: In Live Bridge mode while robot is speaking (half-duplex mute active),
        /// "Quay sang trái" is muted, while "Robot dừng lại" MUST trigger E-STOP locally in 0 ms
        /// without waiting for HTTP and without sending any network request.
        /// </summary>
        [UnityTest]
        public IEnumerator LiveStopDuringSpeechDoesNotWaitForHttp()
        {
            const string dummyJson =
                "{\"ok\":true,\"request_id\":\"qa_2\",\"mode\":\"rule_fallback\",\"accepted\":true," +
                "\"intent\":\"dung_lai\",\"shape\":\"none\",\"color\":\"none\",\"target_bin\":0," +
                "\"confidence\":{\"intent\":0.98,\"shape\":0.95,\"color\":0.95},\"note\":\"ok\"}";

            using var mockServer = new HeldVoiceHttpFixture(dummyJson);
            bridgeClient.BaseUrl = mockServer.BaseUrl;
            voiceRouter.UseLiveBridge = true;
            wristCam.UseLiveBridge = false;

            Assert.That(machine.ArmSystem(), Is.EqualTo(CommandResult.Accepted));

            // Robot begins speaking -> half-duplex lock active
            speechFeedback.SpeakConfirm("Đang phát phản hồi thử nghiệm bán song công.", 2.5f);
            Assert.That(speechFeedback.IsSpeaking, Is.True);

            // Normal motion command MUST be blocked by half-duplex mute
            voiceRouter.SubmitTextCommand("Quay sang trái", bypassHalfDuplex: false);
            Assert.That(voiceRouter.LastResult.Accepted, Is.False);
            Assert.That(voiceRouter.LastResult.Note, Is.EqualTo("half_duplex_muted"));
            Assert.That(machine.State, Is.EqualTo(PickPlaceState.Idle));

            // Emergency stop MUST execute locally in 0 ms even with Bridge ON, speech active, and HTTP held!
            int epochBefore = voiceRouter.SafetyEpoch;
            voiceRouter.SubmitTextCommand("Robot dừng lại", bypassHalfDuplex: false);

            // Synchronous immediate assertion on the SAME frame (no yield, HTTP gate still closed!)
            Assert.That(machine.State, Is.EqualTo(PickPlaceState.EmergencyStopped));
            Assert.That(voiceRouter.LastResult.Intent, Is.EqualTo("dung_lai"));
            Assert.That(voiceRouter.LastExecutionResult, Is.EqualTo(CommandResult.Accepted));
            Assert.That(voiceRouter.SafetyEpoch, Is.GreaterThan(epochBefore));

            yield return null;
            Assert.That(mockServer.ReceivedCount, Is.EqualTo(0), "Local E-STOP pre-emption must not wait for or send HTTP");
        }

        private sealed class HeldVoiceHttpFixture : IDisposable
        {
            private readonly TcpListener listener;
            private readonly ManualResetEventSlim releaseGate = new ManualResetEventSlim(false);
            private readonly CancellationTokenSource cts = new CancellationTokenSource();
            private readonly string responseJson;
            private int receivedCount;

            public string BaseUrl { get; }
            public int ReceivedCount => Volatile.Read(ref receivedCount);

            public HeldVoiceHttpFixture(string jsonBody)
            {
                responseJson = jsonBody;
                listener = new TcpListener(IPAddress.Loopback, 0);
                listener.Start();
                int port = ((IPEndPoint)listener.LocalEndpoint).Port;
                BaseUrl = $"http://127.0.0.1:{port}";
                Task.Run(AcceptLoop);
            }

            public void ReleaseResponses() => releaseGate.Set();

            private async Task AcceptLoop()
            {
                try
                {
                    while (!cts.IsCancellationRequested)
                    {
                        TcpClient client = await listener.AcceptTcpClientAsync().ConfigureAwait(false);
                        _ = Task.Run(() => HandleClientAsync(client));
                    }
                }
                catch
                {
                    // Listener stopped during Dispose
                }
            }

            private async Task HandleClientAsync(TcpClient client)
            {
                using (client)
                {
                    try
                    {
                        using NetworkStream stream = client.GetStream();
                        var buf = new byte[4096];
                        int read = await stream.ReadAsync(buf, 0, buf.Length, cts.Token).ConfigureAwait(false);
                        if (read <= 0) return;

                        Interlocked.Increment(ref receivedCount);

                        // Hold HTTP response open until test explicitly releases it
                        try { releaseGate.Wait(cts.Token); }
                        catch (OperationCanceledException) { return; }

                        byte[] bodyBytes = Encoding.UTF8.GetBytes(responseJson);
                        string headers =
                            "HTTP/1.1 200 OK\r\n" +
                            "Content-Type: application/json; charset=utf-8\r\n" +
                            $"Content-Length: {bodyBytes.Length}\r\n" +
                            "Connection: close\r\n\r\n";
                        byte[] headerBytes = Encoding.ASCII.GetBytes(headers);
                        await stream.WriteAsync(headerBytes, 0, headerBytes.Length, cts.Token).ConfigureAwait(false);
                        await stream.WriteAsync(bodyBytes, 0, bodyBytes.Length, cts.Token).ConfigureAwait(false);
                        await stream.FlushAsync(cts.Token).ConfigureAwait(false);
                    }
                    catch
                    {
                        // Client closed or test disposed
                    }
                }
            }

            public void Dispose()
            {
                cts.Cancel();
                releaseGate.Set();
                try { listener.Stop(); } catch { }
                releaseGate.Dispose();
                cts.Dispose();
            }
        }
    }
}
