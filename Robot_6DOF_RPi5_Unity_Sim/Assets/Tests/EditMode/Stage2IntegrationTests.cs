using System.Collections.Generic;
using NUnit.Framework;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace HuyRobotics.Sim.Tests
{
    public sealed class Stage2IntegrationTests
    {
        [Test]
        public void VoiceParserCoversAll13IntentsAnd27PromptsAccentedAndUnaccented()
        {
            var seenIntents = new HashSet<string>();
            int checkedCount = 0;

            foreach (var (expIntent, expShape, expColor, phrase) in VoiceCommandRouter.CanonicalPrompts)
            {
                seenIntents.Add(expIntent);
                string[] variants = { phrase, VoiceCommandRouter.NormalizeVietnamese(phrase) };
                foreach (string input in variants)
                {
                    VoiceParseResult res = VoiceCommandRouter.ParseTextOffline(input, VoiceCommandRouter.DefaultMinConfidence);
                    Assert.That(res.Intent, Is.EqualTo(expIntent), $"Input: {input}");
                    Assert.That(res.Shape, Is.EqualTo(expShape), $"Input: {input}");
                    Assert.That(res.Color, Is.EqualTo(expColor), $"Input: {input}");
                    if (expIntent == "nhieu_nen")
                    {
                        Assert.That(res.Accepted, Is.False, $"nhieu_nen must be rejected: {input}");
                    }
                    else
                    {
                        Assert.That(res.Accepted, Is.True, $"Valid prompt must be accepted: {input}");
                        Assert.That(res.Note, Is.EqualTo("ok"));
                        Assert.That(res.IntentConfidence, Is.GreaterThanOrEqualTo(VoiceCommandRouter.DefaultMinConfidence));
                    }
                    checkedCount++;
                }
            }

            Assert.That(seenIntents.SetEquals(VoiceCommandRouter.AllIntents), Is.True, "All 13 intents must be covered");
            Assert.That(checkedCount, Is.EqualTo(54));
        }

        [Test]
        public void VoiceParserEnforcesHardRejectionsAndDomainValidation()
        {
            // nhieu_nen (out-of-domain & empty)
            VoiceParseResult casual = VoiceCommandRouter.ParseTextOffline("Xin chào hôm nay trời rất đẹp");
            Assert.That(casual.Accepted, Is.False);
            Assert.That(casual.Intent, Is.EqualTo("nhieu_nen"));

            VoiceParseResult empty = VoiceCommandRouter.ParseTextOffline("   ");
            Assert.That(empty.Accepted, Is.False);
            Assert.That(empty.Intent, Is.EqualTo("nhieu_nen"));

            // conf < 0.65
            VoiceParseResult weak = VoiceCommandRouter.ParseTextOffline("trai", 0.65f);
            Assert.That(weak.Accepted, Is.False);
            Assert.That(weak.IntentConfidence, Is.LessThan(0.65f));
            Assert.That(weak.Note, Is.EqualTo("low_confidence"));

            VoiceParseResult strict = VoiceCommandRouter.ParseTextOffline("Quay sang trái", 0.99f);
            Assert.That(strict.Accepted, Is.False);
            Assert.That(strict.Note, Is.EqualTo("low_confidence"));

            // missing_target
            VoiceParseResult missing = VoiceCommandRouter.ParseTextOffline("Gắp vật");
            Assert.That(missing.Accepted, Is.False);
            Assert.That(missing.Intent, Is.EqualTo("gap_vat"));
            Assert.That(missing.Note, Is.EqualTo("missing_target"));

            // invalid_pair (4 physically impossible pairs)
            (string phrase, string expectedNote)[] invalidCases =
            {
                ("Gắp khối vuông màu xanh dương", "invalid_pair:vuong+xanh_duong"),
                ("Gắp trụ tròn màu đỏ", "invalid_pair:tru_tron+do"),
                ("Gắp chữ nhật màu trắng", "invalid_pair:chu_nhat+trang"),
                ("Gap tam giac mau vang", "invalid_pair:tam_giac+vang")
            };
            foreach (var (phrase, expNote) in invalidCases)
            {
                VoiceParseResult inv = VoiceCommandRouter.ParseTextOffline(phrase);
                Assert.That(inv.Accepted, Is.False, phrase);
                Assert.That(inv.Intent, Is.EqualTo("gap_vat"), phrase);
                Assert.That(inv.Note, Is.EqualTo(expNote), phrase);
            }

            // Single-attribute gap_vat accepted (spec section 3.3 #4)
            VoiceParseResult shapeOnly = VoiceCommandRouter.ParseTextOffline("Gắp khối vuông");
            Assert.That(shapeOnly.Accepted, Is.True);
            Assert.That(shapeOnly.Shape, Is.EqualTo("vuong"));
            Assert.That(shapeOnly.Color, Is.EqualTo("none"));

            VoiceParseResult colorOnly = VoiceCommandRouter.ParseTextOffline("Gắp màu đỏ");
            Assert.That(colorOnly.Accepted, Is.True);
            Assert.That(colorOnly.Shape, Is.EqualTo("none"));
            Assert.That(colorOnly.Color, Is.EqualTo("do"));

            // Non-gap_vat clears shape/color
            VoiceParseResult nonPick = VoiceCommandRouter.ParseTextOffline("Quay sang trái màu đỏ");
            Assert.That(nonPick.Accepted, Is.True);
            Assert.That(nonPick.Intent, Is.EqualTo("sang_trai"));
            Assert.That(nonPick.Shape, Is.EqualTo("none"));
            Assert.That(nonPick.Color, Is.EqualTo("none"));

            // Emergency stop variants (accented & unaccented) must always match dung_lai
            string[] estopVariants = { "dừng lại", "Robot dừng lại", "dung lai", "dừng khẩn", "dung khan", "dừng khẩn cấp", "stop", "estop" };
            foreach (string phrase in estopVariants)
            {
                VoiceParseResult stopRes = VoiceCommandRouter.ParseTextOffline(phrase);
                Assert.That(stopRes.Accepted, Is.True, phrase);
                Assert.That(stopRes.Intent, Is.EqualTo("dung_lai"), phrase);
            }
        }

        [Test]
        public void HomographyC1ToC4MapsPixelsToExactTableCm()
        {
            var srcPx = new[]
            {
                new Vector2(42f, 34f),   // C1 -> (20.5, 49.5)
                new Vector2(278f, 34f),  // C2 -> (39.5, 49.5)
                new Vector2(42f, 186f),  // C3 -> (20.5, 38.5)
                new Vector2(278f, 186f)  // C4 -> (39.5, 38.5)
            };

            Assert.That(AIBridgeClient.TryComputeHomography(srcPx, out double[] h), Is.True);

            for (int i = 0; i < 4; i++)
            {
                Assert.That(AIBridgeClient.TryApplyHomography(h, srcPx[i], out Vector2 cm), Is.True);
                Assert.That(Vector2.Distance(cm, RobotConfig.MarkersCm[i]), Is.LessThan(0.05f));
            }

            // Center pixel (160, 110) must map to the midpoint of C1..C4 calibration markers (30.0, 43.75) cm
            Assert.That(AIBridgeClient.TryApplyHomography(h, new Vector2(160f, 110f), out Vector2 centerCm), Is.True);
            Vector2 expectedCenter = (RobotConfig.MarkersCm[0] + RobotConfig.MarkersCm[3]) * 0.5f;
            Assert.That(Vector2.Distance(centerCm, expectedCenter), Is.LessThan(0.05f));

            // Degenerate collinear points must be rejected cleanly
            var bad = new[] { Vector2.zero, new Vector2(10, 0), new Vector2(20, 0), new Vector2(30, 0) };
            Assert.That(AIBridgeClient.TryComputeHomography(bad, out _), Is.False);
        }

        [Test]
        public void SavedMainSimulationSceneIncludesWiredStage2Components()
        {
            var scene = EditorSceneManager.OpenScene("Assets/Scenes/MainSimulation.unity", OpenSceneMode.Single);
            Assert.That(scene.IsValid(), Is.True);

            Assert.That(Object.FindFirstObjectByType<PickPlaceStateMachine>(), Is.Not.Null);
            Assert.That(Object.FindFirstObjectByType<AIBridgeClient>(), Is.Not.Null);
            Assert.That(Object.FindFirstObjectByType<WristCameraController>(), Is.Not.Null);
            Assert.That(Object.FindFirstObjectByType<VoiceCommandRouter>(), Is.Not.Null);
            Assert.That(Object.FindFirstObjectByType<RobotSpeechFeedback>(), Is.Not.Null);
            Assert.That(Object.FindFirstObjectByType<OrbitCameraController>(), Is.Not.Null);
            Assert.That(Object.FindFirstObjectByType<ManualInputController>(), Is.Not.Null);
            Assert.That(Object.FindFirstObjectByType<SimulationHUDController>(), Is.Not.Null);
        }
    }
}
