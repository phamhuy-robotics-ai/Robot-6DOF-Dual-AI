using System;
using System.Collections.Generic;
using UnityEngine;

namespace HuyRobotics.Sim
{
    public sealed class Workbench3DBuilder : MonoBehaviour
    {
        // New 1:1 Hiwonder-style matte decal is a full-bleed 2048x2048 square covering 0..60 cm exactly.
        public static readonly Rect DrawingSquarePixels = Rect.MinMaxRect(0, 0, 2048, 2048);
        public const int DrawingWidth = 2048, DrawingHeight = 2048;

        public static Vector2 DrawingToUv(Vector2 cm) =>
            new Vector2(cm.x / 60f, cm.y / 60f);

        public void Build(Mesh board, Mesh triangle, Mesh cylinder, IReadOnlyDictionary<string, Material> material,
                          IReadOnlyDictionary<string, Mesh> armMeshes = null)
        {
            // 1. 60 x 60 x 1.7 cm wooden base board with 1:1 Hiwonder-style matte decal on top
            Transform table = Node("Bàn 60 × 60 cm", transform, Vector3.zero);
            Part(PrimitiveType.Cube, "Mặt bàn gỗ 17mm", table, new Vector3(.30f, -.0085f, .30f),
                new Vector3(.60f, .017f, .60f), material["WoodTray"], true);
            Transform print = Node("Bản vẽ gốc · XY", table, new Vector3(0, .0002f, 0));
            print.gameObject.AddComponent<MeshFilter>().sharedMesh = board;
            print.gameObject.AddComponent<MeshRenderer>().sharedMaterial = material["Drawing"];

            // 2. Real wooden Pick Tray (26 x 20 cm, 1.2 cm walls, 2.4 cm tall) at (30, 46 cm)
            Transform trays = Node("Khay và ô phân loại", transform, Vector3.zero);
            Transform tray = Node("Khay gỗ gắp vật 26 × 20 cm", trays, RobotConfig.DrawingToWorld(RobotConfig.TrayCm));
            WoodenTray(tray, RobotConfig.TrayWidth, RobotConfig.TrayDepth, RobotConfig.TrayFloor, .024f, .012f, material["WoodTray"]);
            for (int i = 0; i < RobotConfig.MarkersCm.Count; i++)
            {
                Transform marker = Node("C" + (i + 1), trays,
                    RobotConfig.DrawingToWorld(RobotConfig.MarkersCm[i], RobotConfig.TrayFloor + .0003f));
                Part(PrimitiveType.Cube, "X", marker, Vector3.zero, new Vector3(.007f, .0003f, .0007f), material["Red"]);
                Part(PrimitiveType.Cube, "Y", marker, Vector3.zero, new Vector3(.0007f, .0003f, .007f), material["Red"]);
            }

            // 3. 4 Flat Hiwonder Circular Sorting Zones (Ø10 cm) — clean invisible trigger sensors on printed circles
            string[] binNames = { "1 · Vuông", "2 · Tam giác", "3 · Chữ nhật", "4 · Trụ tròn" };
            var sensors = new SortingBinSensor[4];
            for (int i = 0; i < sensors.Length; i++)
            {
                Transform bin = Node(binNames[i], trays, RobotConfig.DrawingToWorld(RobotConfig.BinCentersCm[i]));
                Part(PrimitiveType.Cube, "Floor", bin, new Vector3(0, RobotConfig.BinFloor / 2f, 0),
                    new Vector3(RobotConfig.BinSize, RobotConfig.BinFloor, RobotConfig.BinSize), material["PrintWhite"], true, false);
                Transform trigger = Node("Sorting sensor", bin, new Vector3(0, RobotConfig.BinFloor + .034f, 0));
                sensors[i] = trigger.gameObject.AddComponent<SortingBinSensor>();
                sensors[i].Configure((BlockShape)(i + 1));
            }

            // 4. Sculpted Real Fabri Creator Brazo 4.0 (Sky-Blue & White) 6-DOF Arm + Parallel-Gear Gripper
            RobotArm6DOF arm = BuildArm(material, armMeshes);

            // 5. Real Rear Electronics Bay (PSU 20x10, PCB Rev P2.1 10x9, RPi 5 8.5x5.6, LA38 E-Stop)
            Transform electronics = Node("Điện tử · Y 0–13 cm", transform, Vector3.zero);
            BuildElectronics(electronics, material);

            // 6. Simulation Core & Real Wooden Blocks
            Transform runtime = Node("Simulation Core", transform, Vector3.zero);
            Transform objects = Node("Blocks", transform, Vector3.zero);
            BlockSpawner spawner = runtime.gameObject.AddComponent<BlockSpawner>();
            spawner.Configure(objects, new[] { material["Red"], material["Amber"], material["Green"], material["Blue"], material["White"] }, triangle, cylinder);
            runtime.gameObject.AddComponent<PickPlaceStateMachine>().Configure(arm, spawner, sensors);

            // 7. Camera & Studio Lighting
            Camera camera = Node("Workbench Camera", transform, new Vector3(.73f, .74f, -.48f)).gameObject.AddComponent<Camera>();
            camera.transform.LookAt(new Vector3(.30f, .08f, .31f));
            camera.orthographic = true;
            camera.orthographicSize = .42f;
            camera.nearClipPlane = .02f;
            camera.farClipPlane = 5f;
            camera.backgroundColor = new Color(.08f, .105f, .155f);
            camera.clearFlags = CameraClearFlags.SolidColor;
            camera.tag = "MainCamera";

            Light key = Node("Key Light", transform, Vector3.zero).gameObject.AddComponent<Light>();
            key.type = LightType.Directional;
            key.transform.rotation = Quaternion.Euler(48, -32, 0);
            key.intensity = .98f;
            key.shadows = LightShadows.Soft;

            Light fill = Node("Fill Light", transform, Vector3.zero).gameObject.AddComponent<Light>();
            fill.type = LightType.Directional;
            fill.transform.rotation = Quaternion.Euler(36, 138, 0);
            fill.color = new Color(.78f, .86f, 1f);
            fill.intensity = .38f;
        }

        private RobotArm6DOF BuildArm(IReadOnlyDictionary<string, Material> m, IReadOnlyDictionary<string, Mesh> meshes)
        {
            Material sky = m["SkyBlue"];
            Material wht = m["PrintWhite"];
            Material blk = m["MatteBlack"];
            Material slv = m["Silver"];
            Material grf = m["Graphite"];

            Mesh GetMesh(string key) => meshes != null && meshes.TryGetValue(key, out Mesh found) ? found : null;

            Transform root = Node("Servo robot · 6-DOF", transform, RobotConfig.BaseWorld);
            Transform j1 = Node("J1 · Đế · CH0", root, Vector3.zero);
            Transform j2 = Node("J2 · Vai · CH1", j1, new Vector3(0, RobotConfig.L1, 0));
            Transform j3 = Node("J3 · Khuỷu · CH2", j2, new Vector3(0, 0, RobotConfig.L2));
            // Exact Fabri Creator Brazo 4.0 joint order:
            // J4 = Forearm Roll (+Z) at white/blue seam (z = 7.6 cm); J5 = Wrist Pitch (-X) at z = L3 = 11.0 cm!
            const float rollSeamZ = 0.076f;
            Transform j4 = Node("J4 · Xoay ngang cổ tay · CH5", j3, new Vector3(0, 0, rollSeamZ));
            Transform j5 = Node("J5 · Gập lên xuống cổ tay · CH10", j4, new Vector3(0, 0, RobotConfig.L3 - rollSeamZ));
            Transform gripper = Node("J6 · Kẹp hai ngàm · CH15", j5, new Vector3(0, 0, RobotConfig.L4));
            Transform tcp = Node("TCP", gripper, new Vector3(0, 0, RobotConfig.L5));

            // === 1. FIXED WHITE BASE HOUSING Ø18.0 cm WITH 4 SCULPTED U-CHANNEL MOUNTING LEGS ===
            Part(PrimitiveType.Cylinder, "Đĩa đế trắng Ø180", root, new Vector3(0, .0035f, 0),
                new Vector3(RobotConfig.BaseDiameter, .0035f, RobotConfig.BaseDiameter), wht);
            Part(PrimitiveType.Cylinder, "Trụ đế trắng", root, new Vector3(0, .037f, 0),
                new Vector3(.114f, .034f, .114f), wht);
            // Recessed cable exit port on side of white drum (Photos 10 & 11)
            Transform port = Part(PrimitiveType.Cylinder, "Lỗ đi dây đế", root, new Vector3(.056f, .022f, 0),
                new Vector3(.018f, .004f, .018f), wht);
            port.localRotation = Quaternion.Euler(0, 0, 90);
            Transform portHole = Part(PrimitiveType.Cylinder, "Lỗ cáp đen", root, new Vector3(.059f, .022f, 0),
                new Vector3(.010f, .002f, .010f), blk);
            portHole.localRotation = Quaternion.Euler(0, 0, 90);

            Mesh footMesh = GetMesh("UChannelFoot");
            for (int k = 0; k < 4; k++)
            {
                Transform fin = Node($"Chân U đế {k + 1}", root, Vector3.zero);
                fin.localRotation = Quaternion.Euler(0, k * 90f + 45f, 0);
                if (footMesh != null)
                    MeshPart("Rãnh chữ U", fin, new Vector3(0, .004f, .052f), footMesh, wht);
                else
                    Part(PrimitiveType.Cube, "Gân chân", fin, new Vector3(0, .011f, .074f), new Vector3(.022f, .016f, .048f), wht);
                Part(PrimitiveType.Cylinder, "Ốc đế M4", fin, new Vector3(0, .010f, .086f), new Vector3(.006f, .0015f, .006f), slv);
            }

            // === 2. J1: SKY-BLUE TURNTABLE + SCULPTED COBRA-NECK SHOULDER TURRET UP TO L1 = 15.0 cm ===
            Part(PrimitiveType.Cylinder, "Mâm xoay xanh", j1, new Vector3(0, .0755f, 0),
                new Vector3(.114f, .0055f, .114f), sky);
            // Raised central boss on turntable with 3 silver screws (Photos 1, 3, 4)
            Part(PrimitiveType.Cylinder, "Gờ trục xoay xanh", j1, new Vector3(0, .082f, .004f),
                new Vector3(.048f, .003f, .048f), sky);
            for (int s = -1; s <= 1; s++)
                Part(PrimitiveType.Cylinder, "Vít mâm xoay", j1, new Vector3(s * .009f, .0855f, .014f),
                    new Vector3(.0045f, .001f, .0045f), s == 0 ? blk : slv);

            // Asymmetric sculpted sky-blue neck rising on +X side up to J2 axis (Photos 1, 3, 4, 7)
            Mesh turretMesh = GetMesh("ShoulderTurret");
            if (turretMesh != null)
                MeshPart("Cổ trụ vai cong xanh", j1, new Vector3(.002f, .076f, 0), turretMesh, sky);
            else
                Part(PrimitiveType.Cube, "Cổ trụ vai", j1, new Vector3(.004f, .116f, -.004f), new Vector3(.032f, .074f, .046f), sky);

            // Sky-blue cylindrical shoulder housing drum on -X/center side cradling the black MG996R servo
            CylinderAxisX("Trụ ổ trục vai xanh", j1, new Vector3(-.006f, RobotConfig.L1, 0), .054f, .030f, sky);
            // Exposed black MG996R Shoulder servo tucked horizontally into -X pocket (Photos 2, 5, 6, 7)
            Part(PrimitiveType.Cube, "MG996R · J2 Vai", j1, new Vector3(-.028f, RobotConfig.L1 - .002f, -.016f),
                new Vector3(.021f, .021f, .041f), blk);
            // Servo mounting flange + 2 silver screws (Photo 2!)
            Part(PrimitiveType.Cube, "Tai bắt vít MG996R", j1, new Vector3(-.028f, RobotConfig.L1 - .002f, -.010f),
                new Vector3(.022f, .022f, .054f), blk);
            Part(PrimitiveType.Cylinder, "Vít servo vai 1", j1, new Vector3(-.039f, RobotConfig.L1 + .004f, -.033f),
                new Vector3(.004f, .001f, .004f), slv).localRotation = Quaternion.Euler(0, 0, 90);
            Part(PrimitiveType.Cylinder, "Vít servo vai 2", j1, new Vector3(-.039f, RobotConfig.L1 - .008f, -.033f),
                new Vector3(.004f, .001f, .004f), slv).localRotation = Quaternion.Euler(0, 0, 90);

            // === 3. J2: CURVED SKY-BLUE UPPER ARM (L2 = 16.0 cm) WITH HOLLOW CUPPED JOINT BOSSES ===
            Mesh cupMesh = GetMesh("HollowJointCup");
            Mesh upperMesh = GetMesh("CurvedUpperArm");
            if (cupMesh != null)
            {
                // Hollow cupped shoulder boss on +X side (exact Photos 3, 4, 10, 11!)
                MeshPart("Bầu khớp vai rỗng xanh", j2, new Vector3(.022f, 0, 0), cupMesh, sky);
                Part(PrimitiveType.Cube, "Rãnh ốc vai", j2, new Vector3(.022f, 0, 0), new Vector3(.004f, .009f, .016f), grf);
                // Hollow cupped elbow boss at z = L2 on +X side (exact Photos 1, 8, 10, 11!)
                MeshPart("Bầu khớp khuỷu rỗng xanh", j2, new Vector3(.020f, 0, RobotConfig.L2), cupMesh, sky);
                Part(PrimitiveType.Cube, "Rãnh ốc khuỷu", j2, new Vector3(.020f, 0, RobotConfig.L2), new Vector3(.004f, .009f, .016f), grf);
            }
            else
            {
                CylinderAxisX("Nắp khớp vai xanh", j2, new Vector3(.018f, 0, 0), .054f, .034f, sky);
                CylinderAxisX("Nắp khớp khuỷu xanh", j2, new Vector3(.018f, 0, RobotConfig.L2), .052f, .034f, sky);
            }

            if (upperMesh != null)
                MeshPart("Cánh tay trên cong xanh", j2, new Vector3(.018f, 0, 0), upperMesh, sky);
            else
                Part(PrimitiveType.Cube, "Thân cánh tay trên", j2, new Vector3(.018f, 0, RobotConfig.L2 * 0.5f), new Vector3(.030f, .034f, RobotConfig.L2), sky);

            // === 4. J3: SCULPTED WHITE FOREARM + TAPERED SKY-BLUE WRIST CONE (L3 = 11.0 cm) ===
            Mesh forearmMesh = GetMesh("WhiteForearm");
            Mesh coneMesh = GetMesh("BlueWristCone");
            if (forearmMesh != null)
                MeshPart("Vỏ cẳng tay trắng", j3, Vector3.zero, forearmMesh, wht);
            else
                Part(PrimitiveType.Cube, "Cẳng tay trắng", j3, new Vector3(0, 0, .036f), new Vector3(.038f, .040f, .078f), wht);

            // Exposed black MG996R Elbow servo mounted along the -X side of the white forearm (Photos 1, 5, 6, 7, 8!)
            Part(PrimitiveType.Cube, "MG996R · J3 Khuỷu", j3, new Vector3(-.024f, -.002f, .008f),
                new Vector3(.021f, .022f, .041f), blk);
            for (int s = -1; s <= 1; s += 2)
                Part(PrimitiveType.Cylinder, "Ốc servo khuỷu", j3, new Vector3(-.035f, s * .007f, .025f),
                    new Vector3(.0035f, .001f, .0035f), slv).localRotation = Quaternion.Euler(0, 0, 90);

            // Recessed dark top slot showing the embedded black MG90S forearm-roll servo (Photos 1, 8, 11!)
            Part(PrimitiveType.Cube, "Rãnh cửa sổ trắng", j3, new Vector3(0, .016f, .046f),
                new Vector3(.016f, .012f, .030f), grf);
            Part(PrimitiveType.Cube, "MG90S · Xoay cẳng tay", j3, new Vector3(0, .018f, .047f),
                new Vector3(.013f, .011f, .023f), blk);

            // === 4B. J4 (FOREARM ROLL — XOAY NGANG QUANH +Z): SKY-BLUE WRIST CONE + MG90S WRIST-PITCH SERVO ===
            // Smooth tapered sky-blue wrist cone concentric with j4 so J4 rotates smoothly with zero wobble!
            if (coneMesh != null)
                MeshPart("Cổ tay thuôn xanh", j4, Vector3.zero, coneMesh, sky);
            else
                Part(PrimitiveType.Cylinder, "Cổ tay xanh", j4, new Vector3(0, 0, .018f), new Vector3(.036f, .016f, .036f), sky).localRotation = Quaternion.Euler(90, 0, 0);

            // Embedded black MG90S wrist-pitch servo (J5) inside the rotating sky-blue wrist cone (Photo 12!)
            Part(PrimitiveType.Cube, "MG90S · J5 Gập cổ tay", j4, new Vector3(-.012f, -.001f, .019f),
                new Vector3(.014f, .023f, .024f), blk);
            Part(PrimitiveType.Cube, "Tem MG90S", j4, new Vector3(-.0195f, -.001f, .019f),
                new Vector3(.001f, .015f, .015f), m["Violet"]);

            // === 5. J5 (WRIST PITCH — GẬP LÊN/XUỐNG) -> J6: EXACT 4-BAR PARALLEL-GEAR GRIPPER ===
            // Black rounded wrist clevis parented under j5 so J5 pitches the entire black gripper + OV5647 camera up/down!
            Part(PrimitiveType.Cube, "Khớp cổ tay đen", j5, new Vector3(0, -.002f, RobotConfig.L4 * 0.5f),
                new Vector3(.028f, .028f, RobotConfig.L4 + .004f), blk);
            // Black main gripper deck spanning gear pivots (z=2.5cm) to front bar pivots (z=4.2cm)
            Part(PrimitiveType.Cube, "Thân đế kẹp đen", gripper, new Vector3(0, -.003f, .028f),
                new Vector3(.042f, .010f, .036f), blk);
            // Black MG90S gripper servo mounted underneath the right white gear (Photos 3 & 6!)
            Part(PrimitiveType.Cube, "MG90S · J6 Kẹp", gripper, new Vector3(RobotArm6DOF.GearPivotX, -.018f, RobotArm6DOF.GearPivotZ),
                new Vector3(.013f, .023f, .023f), blk);

            // Two real 24-tooth WHITE spur gears meshing on top of the black palm (A_L & A_R)
            Mesh gearMesh = GetMesh("SpurGear");
            Mesh barMesh = GetMesh("LinkBar");
            Transform leftGear = Node("Bánh răng trắng trái", gripper, new Vector3(-RobotArm6DOF.GearPivotX, .0065f, RobotArm6DOF.GearPivotZ));
            BuildWhiteGear(leftGear, gearMesh, barMesh, wht, blk, slv, -1);
            Transform rightGear = Node("Bánh răng trắng phải", gripper, new Vector3(RobotArm6DOF.GearPivotX, .0065f, RobotArm6DOF.GearPivotZ));
            BuildWhiteGear(rightGear, gearMesh, barMesh, wht, blk, slv, 1);

            // Two articulated BLACK 4-bar parallel linkage struts pivoting at B_L & B_R (Photos 1, 2, 4, 6!)
            Transform leftBar = Node("Thanh nối song song trái", gripper, new Vector3(-RobotArm6DOF.BarPivotX, .0035f, RobotArm6DOF.BarPivotZ));
            BuildBlackLinkBar(leftBar, barMesh, blk, slv);
            Transform rightBar = Node("Thanh nối song song phải", gripper, new Vector3(RobotArm6DOF.BarPivotX, .0035f, RobotArm6DOF.BarPivotZ));
            BuildBlackLinkBar(rightBar, barMesh, blk, slv);

            // Two sculpted thick CURVED BLACK PINCER JAWS pinned to BOTH moving 4-bar tips!
            Transform left = Node("Ngàm trái", tcp, Vector3.zero);
            Transform right = Node("Ngàm phải", tcp, Vector3.zero);
            BuildBlackJaw(left, GetMesh("CurvedJawL"), blk, slv, -1);
            BuildBlackJaw(right, GetMesh("CurvedJawR"), blk, slv, 1);

            // === 6. OV5647 WRIST CAMERA ON BLACK HINGED L-BRACKET + CLEAR ACRYLIC PLATE (Mounted on gripper deck!) ===
            Part(PrimitiveType.Cube, "Giá đỡ chữ L đen", gripper, new Vector3(0, .024f, -.002f),
                new Vector3(.024f, .038f, .005f), blk);
            Part(PrimitiveType.Cylinder, "Bu lông bản lề cam", gripper, new Vector3(0, .012f, -.002f),
                new Vector3(.0085f, .016f, .0085f), slv).localRotation = Quaternion.Euler(0, 0, 90);
            Part(PrimitiveType.Cube, "Tấm mica trong", gripper, new Vector3(0, .042f, .003f),
                new Vector3(.034f, .026f, .004f), m["Acrylic"]);
            for (int sx = -1; sx <= 1; sx += 2)
                Part(PrimitiveType.Cylinder, "Vít mica M3", gripper, new Vector3(sx * .007f, .039f, -.002f),
                    new Vector3(.0035f, .010f, .0035f), slv).localRotation = Quaternion.Euler(90, 0, 0);

            // Camera optical axis strictly aligned with +Z (parallel to tcp.forward)
            Transform mount = Node("WristCameraMount · OV5647", gripper, new Vector3(0, .055f, .007f));
            Part(PrimitiveType.Cube, "OV5647 PCB xanh", mount, Vector3.zero,
                new Vector3(.025f, .024f, .002f), m["CameraGreen"]);
            Transform lens = Part(PrimitiveType.Cylinder, "OV5647 lens", mount, new Vector3(0, .002f, .0035f),
                new Vector3(.0085f, .0025f, .0085f), blk);
            lens.localRotation = Quaternion.Euler(90, 0, 0);
            Part(PrimitiveType.Cube, "Cáp cam vàng", mount, new Vector3(0, -.006f, .002f),
                new Vector3(.009f, .008f, .001f), m["Amber"]);

            RobotArm6DOF arm = root.gameObject.AddComponent<RobotArm6DOF>();
            arm.Configure(new[] { j1, j2, j3, j4, j5 }, tcp, left, right, mount, leftGear, rightGear, leftBar, rightBar);
            return arm;
        }

        private static void BuildWhiteGear(Transform parent, Mesh gearMesh, Mesh barMesh, Material white, Material black, Material silver, int sideSign)
        {
            if (gearMesh != null)
                MeshPart("Bánh răng 24 răng", parent, Vector3.zero, gearMesh, white);
            else
                Part(PrimitiveType.Cylinder, "Đĩa bánh răng", parent, Vector3.zero, new Vector3(.028f, .0028f, .028f), white);

            // Integral WHITE drive arm aligned straight along local +Z (length = LinkArmLength = 3.0 cm -> pins directly onto jaw rear lug!)
            if (barMesh != null)
                MeshPart("Cánh tay đòn trắng", parent, Vector3.zero, barMesh, white);
            else
                Part(PrimitiveType.Cube, "Thân tay đòn", parent, new Vector3(0, 0, RobotArm6DOF.LinkArmLength * 0.5f),
                    new Vector3(.0095f, .0045f, RobotArm6DOF.LinkArmLength), white);
            // Raised white pivot ring at tip of white arm (Photos 1, 2, 4!)
            Part(PrimitiveType.Cylinder, "Khuyên chốt trắng", parent, new Vector3(0, .0028f, RobotArm6DOF.LinkArmLength),
                new Vector3(.0065f, .0012f, .0065f), white);

            // Recessed black double-wing servo horn on top of right gear (Photos 1, 2, 4!)
            if (sideSign > 0)
            {
                Part(PrimitiveType.Cube, "Càng servo đen", parent, new Vector3(0, .0030f, 0), new Vector3(.015f, .0018f, .0048f), black);
                Part(PrimitiveType.Cylinder, "Bầu càng servo", parent, new Vector3(0, .0030f, 0), new Vector3(.0075f, .0012f, .0075f), black);
                Part(PrimitiveType.Cylinder, "Vít tâm servo", parent, new Vector3(0, .0044f, 0), new Vector3(.0035f, .001f, .0035f), silver);
            }
            else
            {
                Part(PrimitiveType.Cylinder, "Trục tâm bánh răng", parent, new Vector3(0, .0032f, 0), new Vector3(.0042f, .001f, .0042f), silver);
            }
        }

        private static void BuildBlackLinkBar(Transform parent, Mesh barMesh, Material black, Material silver)
        {
            // Twin stacked black parallel linkage bars (top + bottom sandwich, exact Photos 1 & 6!)
            if (barMesh != null)
            {
                MeshPart("Thanh dẫn trên", parent, new Vector3(0, .0032f, 0), barMesh, black);
                MeshPart("Thanh dẫn dưới", parent, new Vector3(0, -.0075f, 0), barMesh, black);
            }
            else
            {
                Part(PrimitiveType.Cube, "Thanh dẫn", parent, new Vector3(0, 0, RobotArm6DOF.LinkArmLength * 0.5f),
                    new Vector3(.0085f, .0045f, RobotArm6DOF.LinkArmLength), black);
            }
            // Shiny silver M3 hex nut at center pivot B (Photos 1, 2, 4!)
            Part(PrimitiveType.Cylinder, "Đai ốc tâm M3", parent, new Vector3(0, .0068f, 0),
                new Vector3(.0058f, .0018f, .0058f), silver);
        }

        private static void BuildBlackJaw(Transform jaw, Mesh jawMesh, Material black, Material silver, int sideSign)
        {
            if (jawMesh != null)
                MeshPart("Ngàm kẹp cong đen", jaw, Vector3.zero, jawMesh, black);
            else
                Part(PrimitiveType.Cube, "Ngàm đen chính", jaw, new Vector3(0, 0, .016f), new Vector3(.008f, .016f, .064f), black);

            // Shiny silver M3 hex nut right at front-inner 4-bar pivot P_bar (0, 0) — Photos 1, 2, 4, 6!
            Part(PrimitiveType.Cylinder, "Đai ốc ngàm M3", jaw, new Vector3(0, .0092f, 0),
                new Vector3(.0060f, .0020f, .0060f), silver);
        }

        private static void BuildElectronics(Transform parent, IReadOnlyDictionary<string, Material> m)
        {
            // 1. Real 5V 20A Switching PSU (20 x 10 x 4.2 cm) at (12.0, 6.8 cm)
            Transform supply = Node("Nguồn 5V 20A", parent, RobotConfig.DrawingToWorld(new Vector2(12.0f, 6.8f)));
            Part(PrimitiveType.Cube, "Vỏ nhôm 20x10", supply, new Vector3(0, .021f, 0), new Vector3(.198f, .042f, .098f), m["Silver"]);
            for (int i = 0; i < 11; i++)
                Part(PrimitiveType.Cube, "Khe tản nhiệt", supply, new Vector3((i - 5) * .015f, .0423f, 0),
                    new Vector3(.005f, .0007f, .058f), m["Graphite"]);
            Part(PrimitiveType.Cube, "Domino nguồn", supply, new Vector3(.095f, .014f, 0), new Vector3(.012f, .022f, .084f), m["MatteBlack"]);

            // 2. Real Carrier PCB Rev P2.1 (10 x 9 cm) at (30.0, 6.8 cm)
            Transform p2 = Node("PCB Rev P2.1 · 10×9 cm", parent, RobotConfig.DrawingToWorld(new Vector2(30.0f, 6.8f)));
            Part(PrimitiveType.Cube, "Bo mạch PCB", p2, new Vector3(0, .004f, 0), new Vector3(.100f, .004f, .090f), m["CameraGreen"]);
            Part(PrimitiveType.Cube, "STM32 Blue Pill", p2, new Vector3(-.022f, .011f, .014f), new Vector3(.053f, .008f, .023f), m["Blue"]);
            Part(PrimitiveType.Cube, "PCA9685", p2, new Vector3(.014f, .011f, -.016f), new Vector3(.062f, .008f, .025f), m["Blue"]);
            Part(PrimitiveType.Cube, "Đầu thu PS2", p2, new Vector3(-.034f, .012f, -.026f), new Vector3(.024f, .010f, .030f), m["Red"]);
            Part(PrimitiveType.Cube, "XT60 5V", p2, new Vector3(-.040f, .010f, .034f), new Vector3(.016f, .010f, .015f), m["Amber"]);
            for (int c = 0; c < 3; c++)
                Part(PrimitiveType.Cylinder, $"Tụ 2200uF #{c + 1}", p2, new Vector3(-.010f + c * .014f, .014f, .034f),
                    new Vector3(.010f, .010f, .010f), m["MatteBlack"]);

            // 3. Real Raspberry Pi 5 (8.5 x 5.6 cm) at (41.75, 6.8 cm)
            Transform pi = Node("Raspberry Pi 5", parent, RobotConfig.DrawingToWorld(new Vector2(41.75f, 6.8f)));
            Part(PrimitiveType.Cube, "PCB Pi 5", pi, new Vector3(0, .004f, 0), new Vector3(.085f, .004f, .056f), m["CameraGreen"]);
            Part(PrimitiveType.Cube, "Tản nhiệt Pi 5", pi, new Vector3(-.006f, .011f, 0), new Vector3(.042f, .012f, .036f), m["MatteBlack"]);
            for (int i = 0; i < 3; i++)
                Part(PrimitiveType.Cube, "Cổng USB / LAN", pi, new Vector3(.033f, .014f, (i - 1) * .017f),
                    new Vector3(.018f, .018f, .014f), m["Silver"]);

            // 4. Real LA38-11ZS Red Mushroom E-Stop (7 x 7 cm box) at (53.5, 6.8 cm)
            Transform stop = Node("Nút dừng khẩn LA38", parent, RobotConfig.DrawingToWorld(new Vector2(53.5f, 6.8f)));
            Part(PrimitiveType.Cube, "Hộp đế vàng", stop, new Vector3(0, .022f, 0), new Vector3(.066f, .044f, .066f), m["Amber"]);
            Part(PrimitiveType.Cylinder, "Cổ nút đen", stop, new Vector3(0, .049f, 0), new Vector3(.024f, .006f, .024f), m["MatteBlack"]);
            Part(PrimitiveType.Cylinder, "Nấm đỏ LA38", stop, new Vector3(0, .060f, 0), new Vector3(.040f, .008f, .040f), m["Red"]);
        }

        private static void WoodenTray(Transform parent, float width, float depth, float floor, float wall, float thickness, Material wood)
        {
            Part(PrimitiveType.Cube, "Floor", parent, new Vector3(0, floor / 2f, 0),
                new Vector3(width, floor, depth), wood, true, true);
            foreach (int sign in new[] { -1, 1 })
            {
                Part(PrimitiveType.Cube, "Long wall", parent, new Vector3(0, floor + wall / 2f, sign * (depth - thickness) / 2f),
                    new Vector3(width, wall, thickness), wood, true);
                Part(PrimitiveType.Cube, "Side wall", parent, new Vector3(sign * (width - thickness) / 2f, floor + wall / 2f, 0),
                    new Vector3(thickness, wall, depth - 2f * thickness), wood, true);
            }
        }

        private static Transform CylinderAxisX(string name, Transform parent, Vector3 pos, float diameter, float length, Material mat)
        {
            Transform cyl = Part(PrimitiveType.Cylinder, name, parent, pos, new Vector3(diameter, length * 0.5f, diameter), mat);
            cyl.localRotation = Quaternion.Euler(0, 0, 90);
            return cyl;
        }

        private static Transform MeshPart(string name, Transform parent, Vector3 pos, Mesh mesh, Material mat)
        {
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            go.transform.localPosition = pos;
            go.AddComponent<MeshFilter>().sharedMesh = mesh;
            go.AddComponent<MeshRenderer>().sharedMaterial = mat;
            return go.transform;
        }

        private static Transform Node(string name, Transform parent, Vector3 position)
        {
            Transform node = new GameObject(name).transform;
            node.SetParent(parent, false);
            node.localPosition = position;
            return node;
        }

        private static Transform Part(PrimitiveType type, string name, Transform parent, Vector3 position, Vector3 scale,
            Material material, bool collision = false, bool visible = true)
        {
            GameObject piece = GameObject.CreatePrimitive(type);
            piece.name = name;
            piece.transform.SetParent(parent, false);
            piece.transform.localPosition = position;
            piece.transform.localScale = scale;
            piece.GetComponent<Renderer>().sharedMaterial = material;
            piece.GetComponent<Renderer>().enabled = visible;
            if (!collision)
            {
                Collider collider = piece.GetComponent<Collider>();
                if (Application.isPlaying) Destroy(collider);
                else DestroyImmediate(collider);
            }
            return piece.transform;
        }
    }
}
