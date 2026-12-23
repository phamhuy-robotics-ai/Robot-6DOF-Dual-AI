using System;
using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.Rendering;

namespace HuyRobotics.Sim.Editor
{
    public static class UnitySimSceneSetup
    {
        public const string ScenePath = "Assets/Scenes/MainSimulation.unity";
        public const string TexturePath = "Assets/Textures/vung_lam_viec_60x60cm.png";
        public const string AssetsPath = "Assets/Generated/Phase1Workbench.asset";
        public const string Stage2RootName = "Stage 2 · Integration & HUD";

        [MenuItem("HuyRobotics/Build Main Simulation Scene")]
        public static void BuildMainSimulationScene()
        {
            if (EditorApplication.isPlayingOrWillChangePlaymode)
                throw new InvalidOperationException("Exit Play Mode to rebuild the workbench.");
            if (!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
            Directory.CreateDirectory("Assets/Scenes");
            Directory.CreateDirectory("Assets/Generated");
            AssetDatabase.Refresh();

            Texture2D texture = AssetDatabase.LoadAssetAtPath<Texture2D>(TexturePath);
            if (texture == null) throw new FileNotFoundException("Missing board drawing", TexturePath);
            var importer = (TextureImporter)AssetImporter.GetAtPath(TexturePath);
            if (importer.textureCompression != TextureImporterCompression.Uncompressed ||
                importer.maxTextureSize != 4096 || importer.mipmapEnabled ||
                importer.wrapMode != TextureWrapMode.Clamp || importer.npotScale != TextureImporterNPOTScale.None)
            {
                importer.textureCompression = TextureImporterCompression.Uncompressed;
                importer.maxTextureSize = 4096;
                importer.mipmapEnabled = false;
                importer.wrapMode = TextureWrapMode.Clamp;
                importer.npotScale = TextureImporterNPOTScale.None;
                importer.SaveAndReimport();
                texture = AssetDatabase.LoadAssetAtPath<Texture2D>(TexturePath);
            }

            Scene scene;
            if (File.Exists(ScenePath))
            {
                scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
                var generated = Array.Find(scene.GetRootGameObjects(), obj => obj.GetComponent<Workbench3DBuilder>() != null);
                if (generated == null) throw new InvalidOperationException($"Existing scene is not a generated workbench: {ScenePath}");
                UnityEngine.Object.DestroyImmediate(generated);

                var prevStage2 = Array.Find(scene.GetRootGameObjects(), obj => obj.name == Stage2RootName);
                if (prevStage2 != null) UnityEngine.Object.DestroyImmediate(prevStage2);
            }
            else scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            Mesh board = LoadOrAddBoard();
            // Right-triangle prism matching user's real wooden right triangles (4cm isosceles & 5.8x2.8x6.4cm)
            Mesh triangle = LoadOrAddPrism("Triangular block", new[] { new Vector2(-.5f, -.5f), new Vector2(.5f, -.5f), new Vector2(-.5f, .5f) }, forceRebuild: true);
            var circle = new Vector2[20];
            for (int i = 0; i < circle.Length; i++)
            {
                float angle = 2 * Mathf.PI * i / circle.Length;
                circle[i] = new Vector2(Mathf.Cos(angle), -Mathf.Sin(angle)) / 2;
            }
            Mesh cylinder = LoadOrAddPrism("Cylinder block", circle);

            // Sculpted procedural CAD meshes matching Fabri Creator Brazo 4.0 + parallel-gear gripper
            var armMeshes = new Dictionary<string, Mesh>
            {
                ["UChannelFoot"] = SaveOrReplaceMesh(FabriCreatorMeshBuilder.CreateUChannelFoot("Fabri_UChannelFoot")),
                ["ShoulderTurret"] = SaveOrReplaceMesh(FabriCreatorMeshBuilder.CreateShoulderTurret("Fabri_ShoulderTurret", RobotConfig.L1 - 0.074f)),
                ["HollowJointCup"] = SaveOrReplaceMesh(FabriCreatorMeshBuilder.CreateHollowJointCup("Fabri_HollowJointCup", 0.0265f, 0.0175f, 0.030f, 0.016f)),
                ["CurvedUpperArm"] = SaveOrReplaceMesh(FabriCreatorMeshBuilder.CreateCurvedUpperArm("Fabri_CurvedUpperArm", RobotConfig.L2)),
                ["WhiteForearm"] = SaveOrReplaceMesh(FabriCreatorMeshBuilder.CreateWhiteForearmShell("Fabri_WhiteForearm", 0.080f)),
                ["BlueWristCone"] = SaveOrReplaceMesh(FabriCreatorMeshBuilder.CreateBlueWristCone("Fabri_BlueWristCone", 0.036f)),
                ["SpurGear"] = SaveOrReplaceMesh(FabriCreatorMeshBuilder.CreateSpurGear("Fabri_SpurGear")),
                ["LinkBar"] = SaveOrReplaceMesh(FabriCreatorMeshBuilder.CreateLinkBar("Fabri_LinkBar", RobotArm6DOF.LinkArmLength)),
                ["CurvedJawL"] = SaveOrReplaceMesh(FabriCreatorMeshBuilder.CreateCurvedPincerJaw("Fabri_CurvedJawL", -1)),
                ["CurvedJawR"] = SaveOrReplaceMesh(FabriCreatorMeshBuilder.CreateCurvedPincerJaw("Fabri_CurvedJawR", 1)),
            };

            var materials = new Dictionary<string, Material>
            {
                ["Drawing"] = MakeMaterial("Drawing", Color.white, "Unlit/Texture"),
                ["Graphite"] = MakeMaterial("Graphite", new Color32(34, 41, 50, 255), metallic: .35f),
                ["Silver"] = MakeMaterial("Silver", new Color32(175, 185, 195, 255), metallic: .45f),
                ["Servo"] = MakeMaterial("Servo", new Color32(28, 30, 36, 255)),
                ["SkyBlue"] = MakeMaterial("SkyBlue", new Color32(58, 178, 240, 255), metallic: .05f),
                ["PrintWhite"] = MakeMaterial("PrintWhite", new Color32(242, 245, 248, 255), metallic: .02f),
                ["MatteBlack"] = MakeMaterial("MatteBlack", new Color32(24, 26, 30, 255), metallic: .08f),
                ["WoodTray"] = MakeMaterial("WoodTray", new Color32(208, 178, 132, 255), metallic: .0f),
                ["Acrylic"] = MakeMaterial("Acrylic", new Color32(205, 222, 232, 255), metallic: .15f),
                ["CameraGreen"] = MakeMaterial("CameraGreen", new Color32(34, 138, 72, 255), metallic: .10f),
                ["Rubber"] = MakeMaterial("Rubber", new Color32(20, 24, 29, 255)),
                ["Tray"] = MakeMaterial("Tray", new Color32(186, 144, 96, 255)),
                ["Violet"] = MakeMaterial("Violet", new Color32(169, 64, 170, 255)),
                ["Red"] = MakeMaterial("Red", new Color32(220, 46, 44, 255)),
                ["Green"] = MakeMaterial("Green", new Color32(46, 160, 74, 255)),
                ["Amber"] = MakeMaterial("Amber", new Color32(242, 178, 32, 255)),
                ["Blue"] = MakeMaterial("Blue", new Color32(36, 122, 224, 255)),
                ["White"] = MakeMaterial("White", new Color32(245, 242, 232, 255)),
                ["LED"] = MakeMaterial("LED", new Color32(112, 255, 83, 255))
            };
            materials["Drawing"].mainTexture = texture;
            EditorUtility.SetDirty(materials["Drawing"]);

            var root = new GameObject("Huy Robotics · Servo Simulation");
            root.AddComponent<Workbench3DBuilder>().Build(board, triangle, cylinder, materials, armMeshes);

            // Stage 2b: Attach integration, OV5647 PiP, Voice 13-intent + TTS, Orbit Cam & HUD in separate root
            AttachStage2Integration(root);

            RenderSettings.ambientMode = AmbientMode.Flat;
            RenderSettings.ambientLight = new Color(.36f, .38f, .42f);
            EditorSceneManager.MarkSceneDirty(scene);
            if (!EditorSceneManager.SaveScene(scene, ScenePath)) throw new IOException($"Could not save {ScenePath}");
            AssetDatabase.SaveAssets();
            if (!Array.Exists(EditorBuildSettings.scenes, item => item.path == ScenePath))
            {
                var scenes = new List<EditorBuildSettingsScene>(EditorBuildSettings.scenes);
                scenes.Insert(0, new EditorBuildSettingsScene(ScenePath, true));
                EditorBuildSettings.scenes = scenes.ToArray();
            }
            Debug.Log($"Built {ScenePath} (Phase 1 + Stage 2b) using {Application.unityVersion}; pipeline={GraphicsSettings.currentRenderPipeline?.name ?? "Built-in"}");
        }

        private static void AttachStage2Integration(GameObject workbenchRoot)
        {
            PickPlaceStateMachine machine = workbenchRoot.GetComponentInChildren<PickPlaceStateMachine>(true);
            Camera mainCamera = workbenchRoot.GetComponentInChildren<Camera>(true);

            var stage2 = new GameObject(Stage2RootName);
            AIBridgeClient bridgeClient = stage2.AddComponent<AIBridgeClient>();
            RealPi5SyncClient pi5Sync = stage2.AddComponent<RealPi5SyncClient>();
            WristCameraController wristCam = stage2.AddComponent<WristCameraController>();
            RobotSpeechFeedback speech = stage2.AddComponent<RobotSpeechFeedback>();
            VoiceCommandRouter voice = stage2.AddComponent<VoiceCommandRouter>();
            OrbitCameraController orbit = stage2.AddComponent<OrbitCameraController>();
            ManualInputController manual = stage2.AddComponent<ManualInputController>();
            SimulationHUDController hud = stage2.AddComponent<SimulationHUDController>();

            pi5Sync.Configure(machine);
            wristCam.Configure(machine, bridgeClient);
            voice.Configure(machine, bridgeClient, speech);
            orbit.Configure(mainCamera, wristCam);
            manual.Configure(machine, speech);
            hud.Configure(machine, wristCam, voice, speech, orbit, bridgeClient);
        }

        [MenuItem("HuyRobotics/Capture Stage 2 HUD Preview")]
        public static void CaptureStage2HudPreview()
        {
            if (!File.Exists(ScenePath)) BuildMainSimulationScene();
            Scene scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);

            PickPlaceStateMachine machine = UnityEngine.Object.FindFirstObjectByType<PickPlaceStateMachine>();
            WristCameraController wristCam = UnityEngine.Object.FindFirstObjectByType<WristCameraController>();
            OrbitCameraController orbit = UnityEngine.Object.FindFirstObjectByType<OrbitCameraController>();
            SimulationHUDController hud = UnityEngine.Object.FindFirstObjectByType<SimulationHUDController>();
            RobotSpeechFeedback speech = UnityEngine.Object.FindFirstObjectByType<RobotSpeechFeedback>();

            if (machine == null || wristCam == null || orbit == null || hud == null)
                throw new InvalidOperationException("MainSimulation.unity is missing Stage 2 components.");

            // Populate 10 blocks in tray (edit-time preview only; never saved back to scene)
            machine.Spawner.ResetTray(6);

            // Pose the arm to inspect the pick tray from above so OV5647 PiP captures live blocks + Homography
            Vector3 inspectPos = RobotConfig.DrawingToWorld(new Vector2(30f, 41.5f), 0.195f);
            if (Kinematics6DOF.SolveDown(inspectPos, 0f, RobotConfig.OpenGripper, out JointPose inspectPose) == IkFailure.None)
                machine.Arm.ApplyPose(inspectPose);

            orbit.ApplyPreset(CameraViewPreset.Overview);
            wristCam.EnsureInitialized();
            wristCam.CaptureAndProcessFrame();

            hud.EnsureHudBuilt();
            speech?.SpeakConfirm("Đã nhận lệnh: Gắp khối vuông màu đỏ — sẵn sàng vận hành.");
            hud.AppendTerminalLine("[VOICE] \"Gắp khối vuông màu đỏ\" -> gap_vat (vuong/do, conf=0.98) | OK");
            hud.AppendTerminalLine("RX < OK STATUS pca=1 ps2=0 armed=0 spd=180 s1=90 s2=90 s3=90 s4=90 s5=90 s6=90");
            hud.RefreshAllDisplays();

            const int width = 1280;
            const int height = 720;
            var rt = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32);
            rt.Create();

            Camera mainCam = orbit.TargetCamera != null ? orbit.TargetCamera : Camera.main;
            RenderTexture prevMainRt = mainCam.targetTexture;
            mainCam.targetTexture = rt;
            mainCam.aspect = (float)width / height;
            mainCam.Render();
            mainCam.targetTexture = prevMainRt;

            // Composite uGUI Canvas cleanly onto the same 1280x720 RenderTexture
            var uiCamGo = new GameObject("TempPreviewUICam");
            Camera uiCam = uiCamGo.AddComponent<Camera>();
            uiCam.clearFlags = CameraClearFlags.Depth;
            uiCam.cullingMask = 1 << 5;
            uiCam.orthographic = true;
            uiCam.nearClipPlane = 0.1f;
            uiCam.farClipPlane = 10f;
            uiCam.aspect = (float)width / height;
            uiCam.targetTexture = rt;

            Canvas canvas = hud.HudCanvas;
            RenderMode prevMode = canvas.renderMode;
            Camera prevWorldCam = canvas.worldCamera;
            float prevPlaneDist = canvas.planeDistance;
            canvas.renderMode = RenderMode.ScreenSpaceCamera;
            canvas.worldCamera = uiCam;
            canvas.planeDistance = 1f;
            Canvas.ForceUpdateCanvases();
            uiCam.Render();

            RenderTexture prevActive = RenderTexture.active;
            RenderTexture.active = rt;
            var tex = new Texture2D(width, height, TextureFormat.RGBA32, false);
            tex.ReadPixels(new Rect(0, 0, width, height), 0, 0, false);
            tex.Apply(false, false);
            RenderTexture.active = prevActive;

            string outDir = Path.GetFullPath("04_verification");
            Directory.CreateDirectory(outDir);
            string outPath = Path.Combine(outDir, "G2-hud-preview.png");
            File.WriteAllBytes(outPath, tex.EncodeToPNG());

            // Cleanup preview objects without saving dirty scene state
            canvas.renderMode = prevMode;
            canvas.worldCamera = prevWorldCam;
            canvas.planeDistance = prevPlaneDist;
            UnityEngine.Object.DestroyImmediate(uiCamGo);
            UnityEngine.Object.DestroyImmediate(tex);
            rt.Release();
            UnityEngine.Object.DestroyImmediate(rt);

            // Reload clean saved scene so MainSimulation.unity stays pristine
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            Debug.Log($"Captured Stage 2 HUD preview ({width}x{height}) to {outPath}");
        }

        [MenuItem("HuyRobotics/Capture Arm Close-Up Preview")]
        public static void CaptureArmCloseupPreview()
        {
            if (!File.Exists(ScenePath)) BuildMainSimulationScene();
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            PickPlaceStateMachine machine = UnityEngine.Object.FindFirstObjectByType<PickPlaceStateMachine>();
            machine.Spawner.ResetTray(6);
            // Pose arm in iconic sculpted side-3/4 view showing curved upper arm, hollow joint cups, white forearm, blue wrist & 24-tooth gripper
            machine.Arm.ApplyPose(new JointPose(0f, 68f, -62f, 0f, -25f, 130f));

            const int width = 1280, height = 960;
            var rt = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32);
            rt.Create();
            var camGo = new GameObject("TempCloseupCam");
            Camera cam = camGo.AddComponent<Camera>();
            cam.backgroundColor = new Color(0.11f, 0.14f, 0.20f);
            cam.clearFlags = CameraClearFlags.SolidColor;
            cam.fieldOfView = 34f;
            cam.nearClipPlane = 0.02f;
            cam.farClipPlane = 5f;
            // Side-front 3/4 hero angle capturing full sculpted Fabri Creator arm from U-channel base to 24-tooth gripper
            Vector3 basePos = RobotConfig.BaseWorld;
            cam.transform.position = basePos + new Vector3(0.46f, 0.36f, 0.30f);
            cam.transform.LookAt(basePos + new Vector3(0.0f, 0.18f, 0.09f));
            cam.targetTexture = rt;
            cam.Render();

            RenderTexture prev = RenderTexture.active;
            RenderTexture.active = rt;
            var tex = new Texture2D(width, height, TextureFormat.RGBA32, false);
            tex.ReadPixels(new Rect(0, 0, width, height), 0, 0, false);
            tex.Apply(false, false);
            RenderTexture.active = prev;

            string outPath = Path.Combine(Path.GetFullPath("04_verification"), "G5-arm-closeup.png");
            File.WriteAllBytes(outPath, tex.EncodeToPNG());
            // Also capture a dedicated top-3/4 macro close-up of the 4-bar parallel-gear gripper WIDE OPEN (matching Photos 1 & 2!)
            machine.Arm.ApplyPose(new JointPose(0f, 68f, -62f, 0f, -6f, RobotConfig.OpenGripper));
            Transform tcpT = machine.Arm.Tcp;
            Vector3 gripCenter = tcpT.position - tcpT.forward * 0.025f;
            cam.fieldOfView = 32f;
            cam.transform.position = gripCenter + tcpT.up * 0.16f + tcpT.forward * 0.11f + tcpT.right * 0.03f;
            cam.transform.LookAt(gripCenter, tcpT.up);
            cam.Render();
            RenderTexture.active = rt;
            tex.ReadPixels(new Rect(0, 0, width, height), 0, 0, false);
            tex.Apply(false, false);
            RenderTexture.active = prev;
            string gripPath = Path.Combine(Path.GetFullPath("04_verification"), "G6-gripper-closeup.png");
            File.WriteAllBytes(gripPath, tex.EncodeToPNG());

            UnityEngine.Object.DestroyImmediate(camGo);
            UnityEngine.Object.DestroyImmediate(tex);
            rt.Release();
            UnityEngine.Object.DestroyImmediate(rt);
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            Debug.Log($"Captured arm & gripper close-ups to {outPath} and {gripPath}");
        }

        private static Mesh LoadOrAddBoard()
        {
            const string name = "Phase1Workbench";
            Mesh existing = AssetDatabase.LoadMainAssetAtPath(AssetsPath) as Mesh;
            const float size = RobotConfig.TableSize;
            var verts = new[] { Vector3.zero, new Vector3(0, 0, size), new Vector3(size, 0, size), new Vector3(size, 0, 0) };
            var uvs = new[]
            {
                Workbench3DBuilder.DrawingToUv(new Vector2(0, 0)), Workbench3DBuilder.DrawingToUv(new Vector2(0, 60)),
                Workbench3DBuilder.DrawingToUv(new Vector2(60, 60)), Workbench3DBuilder.DrawingToUv(new Vector2(60, 0))
            };
            var tris = new[] { 0, 1, 2, 0, 2, 3 };
            if (existing != null && existing.name == name)
            {
                existing.vertices = verts;
                existing.uv = uvs;
                existing.triangles = tris;
                existing.RecalculateNormals();
                EditorUtility.SetDirty(existing);
                return existing;
            }
            if (File.Exists(AssetsPath)) throw new IOException($"Generated asset path already in use: {AssetsPath}");
            Mesh mesh = new Mesh { name = name, vertices = verts, uv = uvs, triangles = tris };
            mesh.RecalculateNormals();
            AssetDatabase.CreateAsset(mesh, AssetsPath);
            return mesh;
        }

        private static Mesh SaveOrReplaceMesh(Mesh fresh)
        {
            Mesh existing = FindSubasset<Mesh>(fresh.name);
            if (existing != null)
            {
                existing.Clear();
                existing.SetVertices(fresh.vertices);
                existing.SetTriangles(fresh.triangles, 0);
                existing.RecalculateNormals();
                existing.RecalculateBounds();
                EditorUtility.SetDirty(existing);
                UnityEngine.Object.DestroyImmediate(fresh);
                return existing;
            }
            AssetDatabase.AddObjectToAsset(fresh, AssetsPath);
            return fresh;
        }

        private static T FindSubasset<T>(string name) where T : UnityEngine.Object =>
            Array.Find(AssetDatabase.LoadAllAssetsAtPath(AssetsPath), asset => asset is T && asset.name == name) as T;

        private static Material MakeMaterial(string name, Color color, string shaderName = "Standard", float metallic = 0)
        {
            Material material = FindSubasset<Material>(name);
            Shader shader = Shader.Find(shaderName);
            if (shader == null) throw new InvalidOperationException($"Missing Built-in shader: {shaderName}");
            if (material == null)
            {
                material = new Material(shader) { name = name };
                AssetDatabase.AddObjectToAsset(material, AssetsPath);
            }
            material.shader = shader;
            if (shaderName == "Standard")
            {
                material.color = color;
                material.SetFloat("_Metallic", metallic);
                material.SetFloat("_Glossiness", .20f);
            }
            EditorUtility.SetDirty(material);
            return material;
        }

        private static Mesh LoadOrAddPrism(string name, Vector2[] outline, bool forceRebuild = false)
        {
            Mesh existing = FindSubasset<Mesh>(name);
            if (existing != null && !forceRebuild) return existing;

            var vertices = new List<Vector3>();
            var indices = new List<int>();
            int n = outline.Length;
            foreach (Vector2 point in outline) vertices.Add(new Vector3(point.x, -.5f, point.y));
            foreach (Vector2 point in outline) vertices.Add(new Vector3(point.x, .5f, point.y));
            for (int i = 1; i < n - 1; i++)
            {
                indices.AddRange(new[] { 0, i + 1, i, n, n + i, n + i + 1 });
            }
            for (int i = 0; i < n; i++)
            {
                int j = (i + 1) % n;
                int first = vertices.Count;
                vertices.AddRange(new[] { vertices[i], vertices[j], vertices[j + n], vertices[i + n] });
                indices.AddRange(new[] { first, first + 1, first + 2, first, first + 2, first + 3 });
            }
            Mesh mesh = existing != null ? existing : new Mesh { name = name };
            mesh.Clear();
            mesh.SetVertices(vertices);
            mesh.SetTriangles(indices, 0);
            mesh.RecalculateNormals();
            if (existing == null) AssetDatabase.AddObjectToAsset(mesh, AssetsPath);
            else EditorUtility.SetDirty(mesh);
            return mesh;
        }
    }
}
