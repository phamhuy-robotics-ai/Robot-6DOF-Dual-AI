using System;
using System.Collections.Generic;
using UnityEngine;

namespace HuyRobotics.Sim
{
    /// <summary>
    /// Procedural CAD-grade mesh generator recreating the exact sculpted 3D-printed geometry of the
    /// Fabri Creator Brazo 4.0 (sky-blue & white) 6-DOF arm + black parallel-gear gripper.
    /// </summary>
    public static class FabriCreatorMeshBuilder
    {
        /// <summary>
        /// Lathe-revolved hollow cupped joint boss along the X axis (signature Fabri Creator shoulder & elbow drums).
        /// Outer face at +halfLen has a deep circular recessed cup; inner face at -halfLen is flat.
        /// </summary>
        public static Mesh CreateHollowJointCup(string name, float outerR, float innerR, float length, float cupDepth, int segs = 36)
        {
            float hl = length * 0.5f;
            float ch = 0.0028f; // smooth 3D-printed fillet chamfer
            // Profile points (x along axis, r radius from axis) going around the cross-section
            var profile = new (float x, float r)[]
            {
                (-hl, 0f),
                (-hl, outerR - ch),
                (-hl + ch, outerR),
                (hl - ch, outerR),
                (hl, outerR - ch),
                (hl, innerR + 0.0012f),
                (hl - 0.0012f, innerR),
                (hl - cupDepth, innerR * 0.88f),
                (hl - cupDepth, 0f),
            };
            return BuildLatheX(name, profile, segs);
        }

        /// <summary>
        /// Smoothly curved, chamfered-cross-section sky-blue Upper Arm beam (Fabri Creator Brazo 4.0 L2).
        /// Starts at (0,0,0) and ends at (0,0,L2) with an organic forward/upward C-arch in between.
        /// </summary>
        public static Mesh CreateCurvedUpperArm(string name, float length, float halfW = 0.0155f, float halfH = 0.0175f, float archY = 0.022f, int steps = 18)
        {
            var rings = new List<Vector3[]>();
            Vector2[] section = RoundedRectSection(halfW, halfH, 0.0055f, 3);
            // Trim 1.6 cm inside each end so the curved beam merges seamlessly into the outer rim of both hollow joint cups without poking into the concave cavities!
            float zStart = 0.016f;
            float zEnd = length - 0.016f;
            for (int i = 0; i <= steps; i++)
            {
                float u = (float)i / steps;
                float z = Mathf.Lerp(zStart, zEnd, u);
                float t = z / length;
                // Smooth Fabri Creator C-curve arch: zero at joint centers, peaks smoothly near middle
                float y = archY * Mathf.Sin(t * Mathf.PI);
                // Slight graceful taper at mid-span
                float sx = Mathf.Lerp(1.02f, 0.92f, Mathf.Sin(t * Mathf.PI));
                float sy = Mathf.Lerp(1.04f, 0.88f, Mathf.Sin(t * Mathf.PI));
                // Tangent for perpendicular ring orientation
                float dyDz = (archY * Mathf.PI / length) * Mathf.Cos(t * Mathf.PI);
                Vector3 fwd = new Vector3(0, dyDz, 1f).normalized;
                Vector3 up = Vector3.Cross(fwd, Vector3.right).normalized;
                Vector3 center = new Vector3(0, y, z);

                var ring = new Vector3[section.Length];
                for (int k = 0; k < section.Length; k++)
                    ring[k] = center + Vector3.right * (section[k].x * sx) + up * (section[k].y * sy);
                rings.Add(ring);
            }
            return BuildLoft(name, rings, capStart: true, capEnd: true);
        }

        /// <summary>
        /// Sculpted organic sky-blue Shoulder Turret rising from turntable (y=0) up to J2 axis (y=height).
        /// Sweeps cleanly like a curved cobra neck on the +X side to cradle the black MG996R servo on -X.
        /// </summary>
        public static Mesh CreateShoulderTurret(string name, float height, int steps = 14)
        {
            var rings = new List<Vector3[]>();
            Vector2[] baseSec = RoundedRectSection(0.014f, 0.024f, 0.0065f, 3);
            for (int i = 0; i <= steps; i++)
            {
                float t = (float)i / steps;
                float y = t * height;
                // Sculpted S-sweep in Z and slight outward flare at base
                float z = -0.012f * Mathf.Sin(t * Mathf.PI) - 0.004f * (1f - t);
                float sx = Mathf.Lerp(1.30f, 0.88f, Mathf.SmoothStep(0f, 1f, t));
                float sz = Mathf.Lerp(1.18f, 0.96f, Mathf.SmoothStep(0f, 1f, t));
                Vector3 center = new Vector3(0, y, z);

                var ring = new Vector3[baseSec.Length];
                for (int k = 0; k < baseSec.Length; k++)
                    ring[baseSec.Length - 1 - k] = new Vector3(center.x + baseSec[k].x * sx, y, center.z + baseSec[k].y * sz);
                rings.Add(ring);
            }
            return BuildLoft(name, rings, capStart: true, capEnd: true);
        }

        /// <summary>
        /// Sculpted rounded white Forearm shell (Fabri Creator L3 white section) with organic waist contour.
        /// Spans z = -0.016 .. length along +Z.
        /// </summary>
        public static Mesh CreateWhiteForearmShell(string name, float length = 0.080f, int steps = 18)
        {
            var rings = new List<Vector3[]>();
            Vector2[] sec = RoundedRectSection(0.0195f, 0.0215f, 0.011f, 4);
            float zStart = -0.016f;
            for (int i = 0; i <= steps; i++)
            {
                float t = (float)i / steps;
                float z = Mathf.Lerp(zStart, length, t);
                // Rounded back heel + subtle sculpted waist dip in middle (Photos 10 & 11)
                float heel = t < 0.14f ? Mathf.Sqrt(Mathf.Clamp01(t / 0.14f)) * 0.35f + 0.65f : 1.0f;
                float waist = 1.0f - 0.10f * Mathf.Exp(-Mathf.Pow((t - 0.48f) / 0.16f, 2f));
                float taper = Mathf.Lerp(1.02f, 0.90f, t);
                float sx = heel * waist * taper;
                float sy = heel * (1.0f - 0.06f * Mathf.Exp(-Mathf.Pow((t - 0.48f) / 0.16f, 2f))) * taper;

                var ring = new Vector3[sec.Length];
                for (int k = 0; k < sec.Length; k++)
                    ring[k] = new Vector3(sec[k].x * sx, sec[k].y * sy, z);
                rings.Add(ring);
            }
            return BuildLoft(name, rings, capStart: true, capEnd: true);
        }

        /// <summary>
        /// Smooth tapered sky-blue Wrist Cone continuing from white forearm to J4 wrist pitch pivot (Photo 12).
        /// </summary>
        public static Mesh CreateBlueWristCone(string name, float length = 0.036f, float rStart = 0.0195f, float rEnd = 0.0145f, int segs = 32)
        {
            var rings = new List<Vector3[]>();
            int steps = 10;
            for (int i = 0; i <= steps; i++)
            {
                float t = (float)i / steps;
                float z = t * length;
                // Smooth convex bullet-taper profile
                float r = Mathf.Lerp(rStart, rEnd, Mathf.Pow(t, 1.15f));
                var ring = new Vector3[segs];
                for (int k = 0; k < segs; k++)
                {
                    float a = 2f * Mathf.PI * k / segs;
                    ring[k] = new Vector3(Mathf.Cos(a) * r, Mathf.Sin(a) * r * 1.04f, z);
                }
                rings.Add(ring);
            }
            return BuildLoft(name, rings, capStart: true, capEnd: true);
        }

        /// <summary>
        /// Iconic Fabri Creator U-channel ribbed mounting foot radiating from the white base drum (Photos 1 & 8).
        /// Extruded along +Z (length ~4.8 cm) with twin parallel raised walls and recessed center trough.
        /// </summary>
        public static Mesh CreateUChannelFoot(string name, float width = 0.024f, float height = 0.016f, float length = 0.048f)
        {
            float hw = width * 0.5f;
            float wall = 0.0045f;
            float floor = 0.0045f;
            // 2D cross-section in X-Y plane (counter-clockwise)
            var poly = new Vector2[]
            {
                new Vector2(-hw, 0f),
                new Vector2(hw, 0f),
                new Vector2(hw, height),
                new Vector2(hw - wall, height),
                new Vector2(hw - wall, floor),
                new Vector2(-hw + wall, floor),
                new Vector2(-hw + wall, height),
                new Vector2(-hw, height),
            };
            return ExtrudeZ(name, poly, 0f, length);
        }

        /// <summary>
        /// Real 24-tooth WHITE spur gear (exact Photos 1, 2, 4, 6).
        /// Centered at (0,0,0), gear lies in X-Z plane, extruded along Y.
        /// </summary>
        public static Mesh CreateSpurGear(string name, int teeth = 24, float rootR = 0.0118f, float tipR = 0.0146f, float thickness = 0.0056f)
        {
            var poly = new List<Vector2>(teeth * 5);
            float step = 2f * Mathf.PI / teeth;
            for (int i = 0; i < teeth; i++)
            {
                float a0 = i * step;
                float a1 = a0 + step * 0.16f;
                float a2 = a0 + step * 0.34f;
                float a3 = a0 + step * 0.62f;
                float a4 = a0 + step * 0.80f;
                poly.Add(new Vector2(Mathf.Cos(a0) * rootR, Mathf.Sin(a0) * rootR));
                poly.Add(new Vector2(Mathf.Cos(a1) * rootR, Mathf.Sin(a1) * rootR));
                poly.Add(new Vector2(Mathf.Cos(a2) * tipR, Mathf.Sin(a2) * tipR));
                poly.Add(new Vector2(Mathf.Cos(a3) * tipR, Mathf.Sin(a3) * tipR));
                poly.Add(new Vector2(Mathf.Cos(a4) * rootR, Mathf.Sin(a4) * rootR));
            }
            return ExtrudeY(name, poly.ToArray(), -thickness * 0.5f, thickness * 0.5f);
        }

        /// <summary>
        /// Sculpted thick curved BLACK pincer finger matching Photos 1, 2, 4, 5, 6!
        /// Local origin (0,0,0) sits EXACTLY at the front-inner 4-bar linkage pivot nut (P_bar).
        /// Rear outer lug sits at (sideSign * 0.008, 0, -0.017) where the white gear arm attaches!
        /// Thick vertical profile (1.6 cm tall) curving gracefully outward then back into flat gripping tip.
        /// </summary>
        public static Mesh CreateCurvedPincerJaw(string name, int sideSign, float thickness = 0.016f)
        {
            float s = sideSign; // -1 left jaw, +1 right jaw
            var pts = new Vector2[]
            {
                // Rear outer gear-arm lug at (s*0.008, -0.017)
                new Vector2(s * 0.003f, -0.022f),
                new Vector2(s * 0.012f, -0.021f),
                new Vector2(s * 0.014f, -0.013f),
                // Sweeps forward along outer curved spine of the black finger
                new Vector2(s * 0.010f,  0.004f),
                new Vector2(s * 0.012f,  0.020f),
                new Vector2(s * 0.011f,  0.036f),
                new Vector2(s * 0.005f,  0.050f),
                // Blunt angled gripping fingertip (Photos 1, 2, 4!)
                new Vector2(s * -0.002f, 0.053f),
                new Vector2(s * -0.005f, 0.048f),
                // Concave inner gripping jaw bay
                new Vector2(s * -0.002f, 0.034f),
                new Vector2(s *  0.000f, 0.018f),
                // Inner knuckle around P_bar pivot at (0, 0)
                new Vector2(s * -0.005f, 0.004f),
                new Vector2(s * -0.005f, -0.005f),
                new Vector2(s *  0.001f, -0.012f),
            };
            if (sideSign < 0) Array.Reverse(pts);
            return ExtrudeY(name, pts, -thickness * 0.5f, thickness * 0.5f, useEarClip: true);
        }

        /// <summary>
        /// Rounded-end parallel 4-bar linkage bar extending from (0,0,0) along +Z to (0,0,length).
        /// </summary>
        public static Mesh CreateLinkBar(string name, float length = 0.030f, float halfW = 0.0050f, float thickness = 0.0042f)
        {
            var pts = new List<Vector2>();
            int arc = 6;
            // Front semicircle around (0, length)
            for (int i = 0; i <= arc; i++)
            {
                float a = Mathf.PI * i / arc;
                pts.Add(new Vector2(Mathf.Cos(a) * halfW, length + Mathf.Sin(a) * halfW));
            }
            // Rear semicircle around (0, 0)
            for (int i = 0; i <= arc; i++)
            {
                float a = Mathf.PI + Mathf.PI * i / arc;
                pts.Add(new Vector2(Mathf.Cos(a) * halfW, Mathf.Sin(a) * halfW));
            }
            return ExtrudeY(name, pts.ToArray(), -thickness * 0.5f, thickness * 0.5f);
        }

        // ==================== LOW-LEVEL MESH PRIMITIVES ====================

        private static Vector2[] RoundedRectSection(float hw, float hh, float r, int cornerSteps)
        {
            r = Mathf.Min(r, Mathf.Min(hw * 0.9f, hh * 0.9f));
            var pts = new List<Vector2>();
            (float cx, float cy, float a0)[] corners =
            {
                (hw - r, hh - r, 0f),
                (-hw + r, hh - r, Mathf.PI * 0.5f),
                (-hw + r, -hh + r, Mathf.PI),
                (hw - r, -hh + r, Mathf.PI * 1.5f),
            };
            foreach (var (cx, cy, a0) in corners)
            {
                for (int i = 0; i <= cornerSteps; i++)
                {
                    float a = a0 + (Mathf.PI * 0.5f) * i / cornerSteps;
                    pts.Add(new Vector2(cx + Mathf.Cos(a) * r, cy + Mathf.Sin(a) * r));
                }
            }
            return pts.ToArray();
        }

        private static Mesh BuildLatheX(string name, (float x, float r)[] profile, int segs)
        {
            var verts = new List<Vector3>();
            var tris = new List<int>();
            int rings = profile.Length;
            for (int i = 0; i < rings; i++)
            {
                float x = profile[i].x;
                float r = profile[i].r;
                for (int j = 0; j < segs; j++)
                {
                    float a = 2f * Mathf.PI * j / segs;
                    verts.Add(new Vector3(x, Mathf.Cos(a) * r, Mathf.Sin(a) * r));
                }
            }
            for (int i = 0; i < rings - 1; i++)
            {
                int rowA = i * segs;
                int rowB = (i + 1) * segs;
                for (int j = 0; j < segs; j++)
                {
                    int jn = (j + 1) % segs;
                    tris.Add(rowA + j); tris.Add(rowA + jn); tris.Add(rowB + jn);
                    tris.Add(rowA + j); tris.Add(rowB + jn); tris.Add(rowB + j);
                }
            }
            return FinalizeMesh(name, verts, tris);
        }

        private static Mesh BuildLoft(string name, List<Vector3[]> rings, bool capStart, bool capEnd)
        {
            var verts = new List<Vector3>();
            var tris = new List<int>();
            int n = rings[0].Length;
            for (int i = 0; i < rings.Count; i++) verts.AddRange(rings[i]);

            for (int i = 0; i < rings.Count - 1; i++)
            {
                int a = i * n, b = (i + 1) * n;
                for (int j = 0; j < n; j++)
                {
                    int jn = (j + 1) % n;
                    tris.Add(a + j); tris.Add(a + jn); tris.Add(b + jn);
                    tris.Add(a + j); tris.Add(b + jn); tris.Add(b + j);
                }
            }
            if (capStart)
            {
                Vector3 c = Vector3.zero;
                for (int j = 0; j < n; j++) c += rings[0][j];
                c /= n;
                int ci = verts.Count;
                verts.Add(c);
                for (int j = 0; j < n; j++)
                {
                    int jn = (j + 1) % n;
                    tris.Add(ci); tris.Add(jn); tris.Add(j);
                }
            }
            if (capEnd)
            {
                int last = rings.Count - 1;
                int off = last * n;
                Vector3 c = Vector3.zero;
                for (int j = 0; j < n; j++) c += rings[last][j];
                c /= n;
                int ci = verts.Count;
                verts.Add(c);
                for (int j = 0; j < n; j++)
                {
                    int jn = (j + 1) % n;
                    tris.Add(ci); tris.Add(off + j); tris.Add(off + jn);
                }
            }
            return FinalizeMesh(name, verts, tris);
        }

        private static Mesh ExtrudeY(string name, Vector2[] poly, float yMin, float yMax, bool useEarClip = false)
        {
            int n = poly.Length;
            var verts = new List<Vector3>();
            var tris = new List<int>();

            if (useEarClip)
            {
                List<int> capTris = EarClip(poly);
                int topStart = verts.Count;
                for (int i = 0; i < n; i++) verts.Add(new Vector3(poly[i].x, yMax, poly[i].y));
                for (int i = 0; i < capTris.Count; i += 3)
                {
                    tris.Add(topStart + capTris[i]);
                    tris.Add(topStart + capTris[i + 2]);
                    tris.Add(topStart + capTris[i + 1]);
                }
                int botStart = verts.Count;
                for (int i = 0; i < n; i++) verts.Add(new Vector3(poly[i].x, yMin, poly[i].y));
                for (int i = 0; i < capTris.Count; i += 3)
                {
                    tris.Add(botStart + capTris[i]);
                    tris.Add(botStart + capTris[i + 1]);
                    tris.Add(botStart + capTris[i + 2]);
                }
            }
            else
            {
                Vector2 cen = Vector2.zero;
                for (int i = 0; i < n; i++) cen += poly[i];
                cen /= n;

                int topStart = verts.Count;
                verts.Add(new Vector3(cen.x, yMax, cen.y));
                for (int i = 0; i < n; i++) verts.Add(new Vector3(poly[i].x, yMax, poly[i].y));
                for (int i = 0; i < n; i++)
                {
                    int a = topStart + 1 + i;
                    int b = topStart + 1 + (i + 1) % n;
                    tris.Add(topStart); tris.Add(b); tris.Add(a);
                }

                int botStart = verts.Count;
                verts.Add(new Vector3(cen.x, yMin, cen.y));
                for (int i = 0; i < n; i++) verts.Add(new Vector3(poly[i].x, yMin, poly[i].y));
                for (int i = 0; i < n; i++)
                {
                    int a = botStart + 1 + i;
                    int b = botStart + 1 + (i + 1) % n;
                    tris.Add(botStart); tris.Add(a); tris.Add(b);
                }
            }

            // Crisp side walls (duplicated vertices for flat sharp side shading)
            for (int i = 0; i < n; i++)
            {
                Vector2 p0 = poly[i];
                Vector2 p1 = poly[(i + 1) % n];
                int s = verts.Count;
                verts.Add(new Vector3(p0.x, yMin, p0.y));
                verts.Add(new Vector3(p1.x, yMin, p1.y));
                verts.Add(new Vector3(p1.x, yMax, p1.y));
                verts.Add(new Vector3(p0.x, yMax, p0.y));
                tris.Add(s); tris.Add(s + 2); tris.Add(s + 1);
                tris.Add(s); tris.Add(s + 3); tris.Add(s + 2);
            }
            return FinalizeMesh(name, verts, tris);
        }

        private static Mesh ExtrudeZ(string name, Vector2[] poly, float zMin, float zMax)
        {
            int n = poly.Length;
            var verts = new List<Vector3>();
            var tris = new List<int>();
            // Triangulate simple U-channel via explicit ear-clipping (2D convex/concave safe)
            List<int> capTris = EarClip(poly);

            // Front (+Z)
            int fOff = verts.Count;
            for (int i = 0; i < n; i++) verts.Add(new Vector3(poly[i].x, poly[i].y, zMax));
            for (int i = 0; i < capTris.Count; i += 3)
            {
                tris.Add(fOff + capTris[i]);
                tris.Add(fOff + capTris[i + 2]);
                tris.Add(fOff + capTris[i + 1]);
            }

            // Back (-Z)
            int bOff = verts.Count;
            for (int i = 0; i < n; i++) verts.Add(new Vector3(poly[i].x, poly[i].y, zMin));
            for (int i = 0; i < capTris.Count; i += 3)
            {
                tris.Add(bOff + capTris[i]);
                tris.Add(bOff + capTris[i + 1]);
                tris.Add(bOff + capTris[i + 2]);
            }

            // Side walls
            for (int i = 0; i < n; i++)
            {
                Vector2 p0 = poly[i];
                Vector2 p1 = poly[(i + 1) % n];
                int s = verts.Count;
                verts.Add(new Vector3(p0.x, p0.y, zMin));
                verts.Add(new Vector3(p1.x, p1.y, zMin));
                verts.Add(new Vector3(p1.x, p1.y, zMax));
                verts.Add(new Vector3(p0.x, p0.y, zMax));
                tris.Add(s); tris.Add(s + 1); tris.Add(s + 2);
                tris.Add(s); tris.Add(s + 2); tris.Add(s + 3);
            }
            return FinalizeMesh(name, verts, tris);
        }

        private static List<int> EarClip(Vector2[] poly)
        {
            var result = new List<int>();
            var idx = new List<int>();
            for (int i = 0; i < poly.Length; i++) idx.Add(i);
            int guard = 0;
            while (idx.Count > 3 && guard++ < 256)
            {
                bool clipped = false;
                for (int i = 0; i < idx.Count; i++)
                {
                    int ip = idx[(i - 1 + idx.Count) % idx.Count];
                    int ic = idx[i];
                    int inx = idx[(i + 1) % idx.Count];
                    Vector2 a = poly[ip], b = poly[ic], c = poly[inx];
                    if (Cross(b - a, c - a) <= 1e-8f) continue;
                    bool contains = false;
                    for (int j = 0; j < idx.Count; j++)
                    {
                        int k = idx[j];
                        if (k == ip || k == ic || k == inx) continue;
                        if (PointInTri(poly[k], a, b, c)) { contains = true; break; }
                    }
                    if (!contains)
                    {
                        result.Add(ip); result.Add(ic); result.Add(inx);
                        idx.RemoveAt(i);
                        clipped = true;
                        break;
                    }
                }
                if (!clipped) break;
            }
            if (idx.Count == 3) { result.Add(idx[0]); result.Add(idx[1]); result.Add(idx[2]); }
            return result;
        }

        private static float Cross(Vector2 a, Vector2 b) => a.x * b.y - a.y * b.x;
        private static bool PointInTri(Vector2 p, Vector2 a, Vector2 b, Vector2 c)
        {
            float c1 = Cross(b - a, p - a);
            float c2 = Cross(c - b, p - b);
            float c3 = Cross(a - c, p - c);
            return c1 >= -1e-7f && c2 >= -1e-7f && c3 >= -1e-7f;
        }

        private static Mesh FinalizeMesh(string name, List<Vector3> verts, List<int> tris)
        {
            var mesh = new Mesh { name = name };
            mesh.SetVertices(verts);
            mesh.SetTriangles(tris, 0);
            mesh.RecalculateNormals();
            mesh.RecalculateBounds();
            return mesh;
        }
    }
}
