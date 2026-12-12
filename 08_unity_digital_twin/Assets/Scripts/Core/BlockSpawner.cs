using System;
using System.Collections.Generic;
using UnityEngine;

namespace HuyRobotics.Sim
{
    public sealed class BlockSpawner : MonoBehaviour
    {
        [SerializeField] private Transform blocksRoot;
        [SerializeField] private Material[] colors;
        [SerializeField] private Mesh triangle;
        [SerializeField] private Mesh cylinder;
        [SerializeField] private int seed = 6;
        private readonly List<BlockEntity> blocks = new List<BlockEntity>();
        private bool resetting;

        public event Action BeforeReset;
        public IReadOnlyList<BlockEntity> Blocks => blocks;
        public Transform BlocksRoot => blocksRoot;
        internal bool IsResetting => resetting;
        public bool IsConfigured => blocksRoot != null && colors != null && colors.Length == 5 &&
                                    triangle != null && cylinder != null;

        public static IReadOnlyList<(BlockShape Shape, BlockColor Color)> Inventory { get; } =
            Array.AsReadOnly(new[]
            {
                (BlockShape.Vuong, BlockColor.Do), (BlockShape.Vuong, BlockColor.Trang),
                (BlockShape.TamGiac, BlockColor.Do), (BlockShape.TamGiac, BlockColor.Trang),
                (BlockShape.ChuNhat, BlockColor.Do), (BlockShape.ChuNhat, BlockColor.Vang),
                (BlockShape.ChuNhat, BlockColor.XanhLa), (BlockShape.ChuNhat, BlockColor.XanhDuong),
                (BlockShape.TruTron, BlockColor.XanhLa), (BlockShape.TruTron, BlockColor.Trang)
            });

        public void Configure(Transform root, Material[] palette, Mesh triangleMesh, Mesh cylinderMesh)
        {
            blocksRoot = root;
            colors = palette;
            triangle = triangleMesh;
            cylinder = cylinderMesh;
        }

        private void Start()
        {
            if (blocks.Count == 0) ResetTray(seed);
        }

        public void ResetTray() => ResetTray(seed);

        public void ResetTray(int newSeed)
        {
            if (resetting) return;
            resetting = true;
            try
            {
                BeforeReset?.Invoke();
                foreach (BlockEntity block in blocks)
                {
                    if (block == null) continue;
                    block.gameObject.SetActive(false);
                    Destroy(block.gameObject);
                }
                blocks.Clear();
                seed = newSeed;
                var random = new System.Random(seed);
                var slots = new List<int>();
                for (int i = 0; i < Inventory.Count; i++) slots.Add(i);

                // Spawn all 10 real blocks inside the reachable front-mid zone of the 26x20 cm wooden tray:
                // X in [21.8 .. 38.2 cm] (5 cols, 4.1 cm pitch), Y in {40.0, 46.6 cm} (2 rows, 6.6 cm pitch -> zero overlap for 6cm blocks!)
                // Worst-case radius from base (30, 22.5) = hypot(8.2, 24.1) = 25.46 cm < 26.3 cm straight-down limit!
                foreach ((BlockShape shape, BlockColor color) in Inventory)
                {
                    int index = random.Next(slots.Count);
                    int slot = slots[index];
                    slots.RemoveAt(index);
                    float colCm = 30.0f + (slot % 5 - 2) * 4.1f + ((float)random.NextDouble() - 0.5f) * 0.25f;
                    float rowCm = (slot / 5 == 0 ? 40.0f : 46.6f) + ((float)random.NextDouble() - 0.5f) * 0.25f;
                    Spawn(shape, color, colCm, rowCm);
                }
            }
            finally { resetting = false; }
        }

        public bool InTray(Vector3 world)
        {
            Vector3 offset = world - RobotConfig.DrawingToWorld(RobotConfig.TrayCm);
            return Mathf.Abs(offset.x) < RobotConfig.TrayWidth / 2f &&
                   Mathf.Abs(offset.z) < RobotConfig.TrayDepth / 2f;
        }

        private void Spawn(BlockShape shape, BlockColor color, float xCm, float yCm)
        {
            // Exact real wooden block sizes measured by user:
            // - Vuong: 3 x 3 x 3 cm
            // - ChuNhat: 3 x 6 x 3 cm (standing upright just like user's live camera photo!)
            // - TamGiac Do: right isosceles triangle (hypotenuse 4cm -> legs 2.83 x 2.83 cm, height 3cm)
            // - TamGiac Trang: right triangle 2.8 x 5.8 x 6.4 cm, height 3cm
            // - TruTron XanhLa: Ø3 cm, height 6 cm
            // - TruTron Trang:  Ø3 cm, height 3 cm
            Vector3 size = (shape, color) switch
            {
                (BlockShape.ChuNhat, _) => new Vector3(0.030f, 0.060f, 0.030f),
                (BlockShape.TamGiac, BlockColor.Do) => new Vector3(0.0283f, 0.030f, 0.0283f),
                (BlockShape.TamGiac, _) => new Vector3(0.028f, 0.030f, 0.058f),
                (BlockShape.TruTron, BlockColor.XanhLa) => new Vector3(0.030f, 0.060f, 0.030f),
                (BlockShape.TruTron, _) => new Vector3(0.030f, 0.030f, 0.030f),
                _ => new Vector3(0.030f, 0.030f, 0.030f)
            };

            Mesh mesh = shape == BlockShape.TamGiac ? triangle : shape == BlockShape.TruTron ? cylinder : null;
            GameObject obj = mesh == null ? GameObject.CreatePrimitive(PrimitiveType.Cube) : new GameObject();
            if (mesh != null)
            {
                obj.AddComponent<MeshFilter>().sharedMesh = mesh;
                obj.AddComponent<MeshRenderer>();
                MeshCollider collider = obj.AddComponent<MeshCollider>();
                collider.sharedMesh = mesh;
                collider.convex = true;
            }
            obj.name = RobotConfig.ShapeId(shape) + " " + RobotConfig.ColorId(color);
            obj.transform.SetParent(blocksRoot, false);
            obj.transform.position = RobotConfig.DrawingToWorld(new Vector2(xCm, yCm), RobotConfig.TrayFloor + size.y / 2f);
            obj.transform.localScale = size;
            obj.GetComponent<Renderer>().sharedMaterial = colors[(int)color];
            BlockEntity block = obj.AddComponent<BlockEntity>();
            block.Configure(shape, color, size);
            blocks.Add(block);
        }
    }
}
