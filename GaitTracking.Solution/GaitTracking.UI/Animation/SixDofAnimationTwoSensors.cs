// =============================================================================
// SixDofAnimationTwoSensors.cs — Exact port of SixDofAnimationTwoSensors.py
// Python reference: Gait Tracking With x-IMU/SixDofAnimationTwoSensors.py
//
// Matched Python behaviour:
//   - Colors: orange (S1), cornflowerblue (S2), gray/brown trail lines
//   - escala = 0.25 if fs<=50 else 1.0  → applied to axisLength
//   - Trail='All': draw dots+lines and ALL historical axes (thin, alpha)
//   - Camera: spinning azimuth 100→220°, elevation 10° (view_angle array)
//   - Dynamic bounding box updated every frame, 20% margin
//   - freezeR2: replicates Python L1437-1438 (R_mats_2 always=frame0 for Sensor2)
//   - White background; axis lines linewidth≈0.3 (thin)
//   - SamplePlotFreq: step through samples
//   - 20s freeze at end (extra frames appended by caller)
// =============================================================================
using System;
using System.Collections.Generic;
using System.Numerics;
using Raylib_cs;

namespace GaitTracking.UI.Animation
{
    public static class SixDofAnimationTwoSensors
    {
        // -------------------------------------------------------------------------
        // Run — mirrors Python SixDofAnimation(p1,R1,p2,R2,fs,**kwargs)
        //
        // p1/p2  [N,3]     — positions
        // R1/R2  [3,3,N]   — rotation matrices per frame
        // spinArray         — per-frame azimuth (degrees); if null, computed internally
        // freezeR2          — if true, R2 uses frame 0 for all frames (Python L1437-1438)
        // -------------------------------------------------------------------------
        public static void Run(
            double[,] p1, double[,,] R1,
            double[,] p2, double[,,] R2,
            double fs,
            int      samplePlotFreq = 2,
            double[]? spinArray     = null,
            string   trail          = "All",
            double   axisLength     = 0.009,
            string   xlabel         = "X (m)",
            string   ylabel         = "Y (m)",
            string   zlabel         = "Z (m)",
            string   title          = "6DOF Animation",
            bool     showLegend     = true,
            bool     freezeR2       = true)        // mirrors Python L1437-1438 bug
        {
            int numSamples     = Math.Min(p1.GetLength(0), p2.GetLength(0));
            int numPlotSamples = (numSamples + samplePlotFreq - 1) / samplePlotFreq;

            // Python L111: escala = 0.25 if fs==50.0 else 1.0
            double escala = (fs <= 50.0) ? 0.25 : 1.0;
            double axLen  = escala * axisLength;   // actual axis vector length drawn

            // ---- Python colors ----
            // orange = (255,165,0),  cornflowerblue = (100,149,237)
            Color colS1     = new Color(255, 165,   0, 255);   // orange
            Color colS2     = new Color(100, 149, 237, 255);   // cornflowerblue
            Color colGray   = new Color(160, 160, 160, 255);   // gray (trail S1 line)
            Color colBrown  = new Color(139,  69,  19, 255);   // brown (trail S2 line)
            Color colBg     = new Color(255, 255, 255, 255);   // white (matches matplotlib)
            Color colGround = new Color(200, 200, 200,  60);   // ground shadow

            // ---- Window ----
            Raylib.SetConfigFlags(ConfigFlags.Msaa4xHint);
            Raylib.InitWindow(1280, 960, $"6DOF Animation — {title}");
            Raylib.SetTargetFPS((int)Math.Clamp(Math.Round(fs / samplePlotFreq), 10, 60));

            // ---- Camera initial position ----
            Camera3D camera = new()
            {
                Position   = new Vector3(3f, 3f, 2f),
                Target     = new Vector3(0f, 0f, 0f),
                Up         = new Vector3(0f, 0f, 1f),
                FovY       = 45f,
                Projection = CameraProjection.Perspective
            };

            // ---- Bounding box — Python initialises from frame 0 ----
            // Python L58-63: initialised from p1[0] and p2[0]
            double xMin = Math.Min(p1[0,0], p2[0,0]);
            double xMax = Math.Max(p1[0,0], p2[0,0]);
            double yMin = Math.Min(p1[0,1], p2[0,1]);
            double yMax = Math.Max(p1[0,1], p2[0,1]);
            double zMin = Math.Min(p1[0,2], p2[0,2]);
            double zMax = Math.Max(p1[0,2], p2[0,2]);

            // ---- Trail history ----
            var trail1 = new List<Vector3>();
            var trail2 = new List<Vector3>();

            // ---- Pre-compute FULL bounding box (all samples) — used for initial camDist ----
            // Python initialises from frame 0; we pre-compute to set a sensible initial zoom
            float gxMin=float.MaxValue, gxMax=float.MinValue;
            float gyMin=float.MaxValue, gyMax=float.MinValue;
            float gzMin=float.MaxValue, gzMax=float.MinValue;
            for (int i = 0; i < numSamples; i++)
            {
                float px1=(float)p1[i,0], py1=(float)p1[i,1], pz1=(float)p1[i,2];
                float px2=(float)p2[i,0], py2=(float)p2[i,1], pz2=(float)p2[i,2];
                if(px1<gxMin)gxMin=px1; if(px1>gxMax)gxMax=px1;
                if(py1<gyMin)gyMin=py1; if(py1>gyMax)gyMax=py1;
                if(pz1<gzMin)gzMin=pz1; if(pz1>gzMax)gzMax=pz1;
                if(px2<gxMin)gxMin=px2; if(px2>gxMax)gxMax=px2;
                if(py2<gyMin)gyMin=py2; if(py2>gyMax)gyMax=py2;
                if(pz2<gzMin)gzMin=pz2; if(pz2>gzMax)gzMax=pz2;
            }
            // Ensure minimum span so initial camera is not degenerate
            float spanGlobal = Math.Max(0.5f, Math.Max(gxMax-gxMin, Math.Max(gyMax-gyMin, gzMax-gzMin)));
            float camDist = Math.Max(1.5f, spanGlobal * 3.0f);
            // Keep gait coords as-is: gait(X,Y,Z) → Raylib(X,Y,Z)
            // camera.Up = Z so gait Z (height) is visual UP, matching matplotlib
            float cxFull = (gxMin+gxMax)*0.5f;
            float cyFull = (gyMin+gyMax)*0.5f;
            float czFull = (gzMin+gzMax)*0.5f;
            camera.Up       = new Vector3(0, 0, 1);  // gait Z = visual UP (like matplotlib)
            camera.Target   = new Vector3(cxFull, cyFull, czFull);
            camera.Position = camera.Target + new Vector3(camDist*0.5f, -camDist, camDist*0.3f);

            int  frame  = 0;
            bool paused = false;

            // =================================================================
            while (!Raylib.WindowShouldClose())
            {
                // ---- Input ----
                if (Raylib.IsKeyPressed(KeyboardKey.Space)) paused = !paused;
                if (Raylib.IsKeyDown(KeyboardKey.Right)) frame = Math.Min(frame + 5, numPlotSamples - 1);
                if (Raylib.IsKeyDown(KeyboardKey.Left))  frame = Math.Max(frame - 5, 0);
                if (Raylib.IsKeyPressed(KeyboardKey.R))
                {
                    frame = 0;
                    trail1.Clear(); trail2.Clear();
                    xMin=p1[0,0]; xMax=p1[0,0]; yMin=p1[0,1]; yMax=p1[0,1]; zMin=p1[0,2]; zMax=p1[0,2];
                }
                if (!paused && frame < numPlotSamples - 1) frame++;

                // si = actual sample index into p1/p2/R1/R2
                int si = Math.Min(frame * samplePlotFreq, numSamples - 1);
                // R2 index: Python always uses frame 0 for Sensor 2 (L1437-1438)
                int si2R = freezeR2 ? 0 : si;

                Vector3 pos1v = V3(p1, si);
                Vector3 pos2v = V3(p2, si);


                // ---- Accumulate trail ----
                if (trail == "All" || trail == "DotsOnly")
                {
                    trail1.Add(pos1v);
                    trail2.Add(pos2v);
                }

                // ---- Update dynamic bounding box — FIRST (Python L144-150) ----
                // Mirrors Python: accumulate position + vector extrema, then set xlim/ylim/zlim
                double vex1 = Math.Max(Math.Abs(R1[0,0,si]), Math.Max(Math.Abs(R1[0,1,si]), Math.Abs(R1[0,2,si]))) * axLen;
                double vey1 = Math.Max(Math.Abs(R1[1,0,si]), Math.Max(Math.Abs(R1[1,1,si]), Math.Abs(R1[1,2,si]))) * axLen;
                double vez1 = Math.Max(Math.Abs(R1[2,0,si]), Math.Max(Math.Abs(R1[2,1,si]), Math.Abs(R1[2,2,si]))) * axLen;
                double vex2 = Math.Max(Math.Abs(R2[0,0,si2R]), Math.Max(Math.Abs(R2[0,1,si2R]), Math.Abs(R2[0,2,si2R]))) * axLen;
                double vey2 = Math.Max(Math.Abs(R2[1,0,si2R]), Math.Max(Math.Abs(R2[1,1,si2R]), Math.Abs(R2[1,2,si2R]))) * axLen;
                double vez2 = Math.Max(Math.Abs(R2[2,0,si2R]), Math.Max(Math.Abs(R2[2,1,si2R]), Math.Abs(R2[2,2,si2R]))) * axLen;

                xMin = Math.Min(xMin, Math.Min(p1[si,0]-vex1, Math.Min(p1[si,0]+vex1, Math.Min(p2[si,0]-vex2, p2[si,0]+vex2))));
                xMax = Math.Max(xMax, Math.Max(p1[si,0]-vex1, Math.Max(p1[si,0]+vex1, Math.Max(p2[si,0]-vex2, p2[si,0]+vex2))));
                yMin = Math.Min(yMin, Math.Min(p1[si,1]-vey1, Math.Min(p1[si,1]+vey1, Math.Min(p2[si,1]-vey2, p2[si,1]+vey2))));
                yMax = Math.Max(yMax, Math.Max(p1[si,1]-vey1, Math.Max(p1[si,1]+vey1, Math.Max(p2[si,1]-vey2, p2[si,1]+vey2))));
                zMin = Math.Min(zMin, Math.Min(p1[si,2]-vez1, Math.Min(p1[si,2]+vez1, Math.Min(p2[si,2]-vez2, p2[si,2]+vez2))));
                zMax = Math.Max(zMax, Math.Max(p1[si,2]-vez1, Math.Max(p1[si,2]+vez1, Math.Max(p2[si,2]-vez2, p2[si,2]+vez2))));

                // Python L152-159: margin=0.2, then ax.set_xlim/ylim/zlim
                double margin = 0.2;
                double xRange = Math.Max(1e-6, xMax - xMin);
                double yRange = Math.Max(1e-6, yMax - yMin);  // gait Y = lateral
                double zRange = Math.Max(1e-6, zMax - zMin);  // gait Z = height
                float cx  = (float)((xMin + xMax) * 0.5);
                float cy  = (float)((yMin + yMax) * 0.5);
                float cz  = (float)((zMin + zMax) * 0.5);
                float dynSpan = (float)Math.Max(xRange, Math.Max(yRange, zRange));
                camDist = Math.Max(1.0f, dynSpan * (1.0f + (float)margin) * 1.8f);

                // ---- Camera: orbits around bbox centre ----
                // azimuth in XY plane (around Z=up axis), elevation tilts up
                // Python: azim=100→220, elev=10°
                double azDeg = spinArray != null
                    ? spinArray[Math.Min(si, spinArray.Length - 1)]
                    : 100.0 + si * (120.0 / Math.Max(1, numSamples - 1));
                double azRad = azDeg * Math.PI / 180.0;
                double elRad = 10.0 * Math.PI / 180.0;  // elevation = 10°

                camera.Up     = new Vector3(0, 0, 1);   // gait Z = visual UP
                camera.Target = new Vector3(cx, cy, cz);
                camera.Position = new Vector3(
                    cx + camDist * (float)(Math.Cos(elRad) * Math.Cos(azRad)),
                    cy + camDist * (float)(Math.Cos(elRad) * Math.Sin(azRad)),
                    cz + camDist * (float)Math.Sin(elRad));

                // ---- DRAW ----
                Raylib.BeginDrawing();
                Raylib.ClearBackground(colBg);   // white, like matplotlib

                Raylib.BeginMode3D(camera);

                // Ground grid
                float gridCell = Math.Max(0.05f, dynSpan / 20f);
                Raylib.DrawGrid(40, gridCell);

                // Ground shadow — project to Z=0 plane (gait Z=0 = ground)
                for (int k = 1; k < trail1.Count; k++)
                {
                    Raylib.DrawLine3D(
                        new Vector3(trail1[k-1].X, trail1[k-1].Y, 0),
                        new Vector3(trail1[k].X,   trail1[k].Y,   0), colGround);
                    Raylib.DrawLine3D(
                        new Vector3(trail2[k-1].X, trail2[k-1].Y, 0),
                        new Vector3(trail2[k].X,   trail2[k].Y,   0), colGround);
                }

                // Trail lines (gray S1, brown S2) — Python L89-90
                if (trail == "All" || trail == "DotsOnly")
                {
                    for (int k = 1; k < trail1.Count; k++)
                        Raylib.DrawLine3D(trail1[k-1], trail1[k], colGray);
                    for (int k = 1; k < trail2.Count; k++)
                        Raylib.DrawLine3D(trail2[k-1], trail2[k], colBrown);

                    // Trail dots — small spheres like Python markersize=5 (very small)
                    foreach (var pt in trail1) Raylib.DrawSphere(pt, 0.002f, colS1);
                    foreach (var pt in trail2) Raylib.DrawSphere(pt, 0.002f, colS2);
                }

                // Axes — Trail='All': draw ALL historical axes (Python L113-123)
                if (trail == "All")
                {
                    for (int k = 0; k < trail1.Count; k++)
                    {
                        int hsi  = Math.Min(k * samplePlotFreq, numSamples - 1);
                        int hsi2 = freezeR2 ? 0 : hsi;
                        DrawAxes(R1, hsi,  trail1[k], axLen, alpha: 128);  // 0.5 alpha
                        DrawAxes(R2, hsi2, trail2[k], axLen, alpha: 128);
                    }
                }
                else
                {
                    // Trail='Off' or 'DotsOnly': current frame only (Python L125-133)
                    DrawAxes(R1, si,  pos1v, axLen, alpha: 255);
                    DrawAxes(R2, si2R, pos2v, axLen, alpha: 255);
                }

                // Current position — small sphere (Python: marker='.', markersize=5)
                Raylib.DrawSphere(pos1v, 0.011f, colS1);
                Raylib.DrawSphere(pos2v, 0.011f, colS2);

                // 3D axis rulers with tick marks (drawn in world space)
                DrawAxisRulers(xMin, xMax, yMin, yMax, zMin, zMax, cx, cy, cz, margin);

                // Vertical lines ground→sensor (Z=0 = ground when Z is visual up)
                Raylib.DrawLine3D(new Vector3(pos1v.X, pos1v.Y, 0), pos1v, new Color((byte)255,(byte)165,(byte)0,(byte)60));
                Raylib.DrawLine3D(new Vector3(pos2v.X, pos2v.Y, 0), pos2v, new Color((byte)100,(byte)149,(byte)237,(byte)60));

                Raylib.EndMode3D();

                // ---- HUD + projected axis tick labels ----
                DrawHud(si, numSamples, fs, pos1v, pos2v,
                        xlabel, ylabel, zlabel, title,
                        showLegend, colS1, colS2, paused, trail1.Count);

                // Axis tick numbers — projected from 3D world to 2D screen
                DrawAxisTickLabels(camera, xMin, xMax, yMin, yMax, zMin, zMax, cx, cy, cz, margin);

                Raylib.EndDrawing();
            }
            // =================================================================

            Raylib.CloseWindow();
        }

        // =========================================================================
        // HUD — Sample counter + position readout + legend
        // =========================================================================
        private static void DrawHud(
            int si, int numSamples, double fs,
            Vector3 pos1, Vector3 pos2,
            string xl, string yl, string zl, string title,
            bool showLegend, Color c1, Color c2, bool paused, int trailLen)
        {
            double t = si / fs;
            string statusStr = paused ? "[PAUSED]" : $"t = {t:F2}s";

            // Semi-transparent black panel (top-left)
            Raylib.DrawRectangle(0, 0, 430, 108, new Color(0,0,0,160));
            // Python title: "6DOF Animation (Sample N of M)"
            Raylib.DrawText($"{title}", 10, 6, 16, Color.White);
            Raylib.DrawText($"Sample {si+1}/{numSamples}   {statusStr}", 10, 26, 15, Color.White);
            Raylib.DrawText($"S1: ({pos1.X:F3}, {pos1.Y:F3}, {pos1.Z:F3}) m", 10, 48, 14, new Color(255,200,80,255));
            Raylib.DrawText($"S2: ({pos2.X:F3}, {pos2.Y:F3}, {pos2.Z:F3}) m", 10, 66, 14, new Color(150,200,255,255));
            Raylib.DrawText("Space:Pause  ←→:Skip  R:Reset", 10, 86, 13, new Color(180,180,180,255));

            // Legend (top-right) — Python uses fig.legend with orange / cornflowerblue
            if (showLegend)
            {
                int lx = Raylib.GetScreenWidth() - 195;
                Raylib.DrawRectangle(lx - 5, 8, 190, 72, new Color(0,0,0,160));
                // Orange square + "Sensor 1"
                Raylib.DrawRectangle(lx, 18, 18, 12, c1);
                Raylib.DrawText("Sensor 1", lx + 24, 16, 16, Color.White);
                // Cornflower square + "Sensor 2"
                Raylib.DrawRectangle(lx, 44, 18, 12, c2);
                Raylib.DrawText("Sensor 2", lx + 24, 42, 16, Color.White);
                // Axis legend
                Raylib.DrawRectangle(lx, 64, 8, 8, Color.Red);   Raylib.DrawText("X",lx+12,63,13,Color.DarkGray);
                Raylib.DrawRectangle(lx+20,64, 8, 8, Color.Green); Raylib.DrawText("Y",lx+34,63,13,Color.DarkGray);
                Raylib.DrawRectangle(lx+40,64, 8, 8, Color.Blue);  Raylib.DrawText("Z",lx+54,63,13,Color.DarkGray);
            }
        }

        // =========================================================================
        // Helpers
        // =========================================================================
        // Coordinate mapping: gait(X,Y,Z) → Raylib(X,Y,Z), camera.Up=(0,0,1) so Z is visual UP
        private static Vector3 V3(double[,] p, int i)
            => new((float)p[i,0], (float)p[i,1], (float)p[i,2]);

        // GetAxis: gait row0=X, row1=Y, row2=Z → Raylib XYZ (Z is up via camera.Up)
        private static Vector3 GetAxis(double[,,] R, int si, int col, double scale)
            => new((float)(R[0,col,si]*scale), (float)(R[1,col,si]*scale), (float)(R[2,col,si]*scale));

        // Draw X(red) Y(green) Z(blue) axes — thin lines like Python linewidth=0.3
        private static void DrawAxes(double[,,] R, int si, Vector3 origin, double scale, byte alpha = 255)
        {
            var colR = new Color((byte)255, (byte)  0, (byte)  0, alpha);
            var colG = new Color((byte)  0, (byte)200, (byte)  0, alpha);
            var colB = new Color((byte)  0, (byte)  0, (byte)255, alpha);
            Raylib.DrawLine3D(origin, origin + GetAxis(R, si, 0, scale), colR);
            Raylib.DrawLine3D(origin, origin + GetAxis(R, si, 1, scale), colG);
            Raylib.DrawLine3D(origin, origin + GetAxis(R, si, 2, scale), colB);
        }

        // =========================================================================
        // Axis Rulers — 3D lines + tick marks at scene boundaries (inside BeginMode3D)
        // Mirrors matplotlib's X/Y/Z axis lines with tick marks
        // =========================================================================
        private static void DrawAxisRulers(
            double xMin, double xMax, double yMin, double yMax,
            double zMin, double zMax, float cx, float cy, float cz, double margin)
        {
            float xLo = (float)(xMin - xMax * 0.02), xHi = (float)(xMax + xMax * 0.02);
            float yLo = (float)(yMin - yMax * 0.02), yHi = (float)(yMax + yMax * 0.02);
            float zLo = (float)(zMin - zMax * 0.02), zHi = (float)(zMax + zMax * 0.02);

            // Axis lines sit at the low-Y, low-Z corner (like matplotlib's 3D axes)
            float axY = yLo, axZ = zLo;
            float ayX = xLo, ayZ = zLo;
            float azX = xLo, azY = yLo;

            var colX = new Color((byte)180, (byte) 60, (byte) 60, (byte)200); // dark-red
            var colY = new Color((byte) 60, (byte)140, (byte) 60, (byte)200); // dark-green
            var colZ = new Color((byte) 60, (byte) 60, (byte)180, (byte)200); // dark-blue
            var colTick = new Color((byte)100,(byte)100,(byte)100,(byte)180);

            // X axis line
            Raylib.DrawLine3D(new Vector3(xLo, axY, axZ), new Vector3(xHi, axY, axZ), colX);
            // Y axis line
            Raylib.DrawLine3D(new Vector3(ayX, yLo, ayZ), new Vector3(ayX, yHi, ayZ), colY);
            // Z axis line
            Raylib.DrawLine3D(new Vector3(azX, azY, zLo), new Vector3(azX, azY, zHi), colZ);

            float ts = 0.01f; // tick half-length in metres

            // X ticks
            var xTicks = NiceTicks(xMin, xMax, 6);
            foreach (var tx in xTicks)
            {
                var tp = new Vector3((float)tx, axY, axZ);
                Raylib.DrawLine3D(tp + new Vector3(0, ts, 0), tp - new Vector3(0, ts, 0), colTick);
                Raylib.DrawLine3D(tp + new Vector3(0, 0, ts), tp - new Vector3(0, 0, ts), colTick);
            }
            // Y ticks
            var yTicks = NiceTicks(yMin, yMax, 6);
            foreach (var ty in yTicks)
            {
                var tp = new Vector3(ayX, (float)ty, ayZ);
                Raylib.DrawLine3D(tp + new Vector3(ts, 0, 0), tp - new Vector3(ts, 0, 0), colTick);
                Raylib.DrawLine3D(tp + new Vector3(0, 0, ts), tp - new Vector3(0, 0, ts), colTick);
            }
            // Z ticks
            var zTicks = NiceTicks(zMin, zMax, 5);
            foreach (var tz in zTicks)
            {
                var tp = new Vector3(azX, azY, (float)tz);
                Raylib.DrawLine3D(tp + new Vector3(ts, 0, 0), tp - new Vector3(ts, 0, 0), colTick);
                Raylib.DrawLine3D(tp + new Vector3(0, ts, 0), tp - new Vector3(0, ts, 0), colTick);
            }
        }

        // =========================================================================
        // Axis Tick Labels — projected 2D text after EndMode3D
        // =========================================================================
        private static void DrawAxisTickLabels(
            Camera3D camera,
            double xMin, double xMax, double yMin, double yMax,
            double zMin, double zMax, float cx, float cy, float cz, double margin)
        {
            float xLo = (float)(xMin - xMax * 0.02);
            float yLo = (float)(yMin - yMax * 0.02);
            float zLo = (float)(zMin - zMax * 0.02);
            float axY = yLo, axZ = zLo;
            float ayX = xLo, ayZ = zLo;
            float azX = xLo, azY = yLo;

            int sw = Raylib.GetScreenWidth(), sh = Raylib.GetScreenHeight();

            // X tick labels
            var xTicks = NiceTicks(xMin, xMax, 6);
            foreach (var tx in xTicks)
            {
                var s = Raylib.GetWorldToScreen(new Vector3((float)tx, axY, axZ), camera);
                if (s.X > 0 && s.X < sw && s.Y > 0 && s.Y < sh)
                {
                    string lbl = FormatTick(tx);
                    Raylib.DrawText(lbl, (int)s.X - 12, (int)s.Y + 3, 13, new Color((byte)180,(byte)50,(byte)50,(byte)230));
                }
            }
            // X axis label
            {
                var s = Raylib.GetWorldToScreen(new Vector3((float)((xMin+xMax)*0.5), axY, axZ), camera);
                if (s.X > 0 && s.X < sw && s.Y > 0 && s.Y < sh)
                    Raylib.DrawText("X (m)", (int)s.X - 16, (int)s.Y + 18, 14, new Color((byte)160,(byte)40,(byte)40,(byte)255));
            }

            // Y tick labels
            var yTicks = NiceTicks(yMin, yMax, 6);
            foreach (var ty in yTicks)
            {
                var s = Raylib.GetWorldToScreen(new Vector3(ayX, (float)ty, ayZ), camera);
                if (s.X > 0 && s.X < sw && s.Y > 0 && s.Y < sh)
                {
                    string lbl = FormatTick(ty);
                    Raylib.DrawText(lbl, (int)s.X - 28, (int)s.Y - 6, 13, new Color((byte)40,(byte)140,(byte)40,(byte)230));
                }
            }
            // Y axis label
            {
                var s = Raylib.GetWorldToScreen(new Vector3(ayX, (float)((yMin+yMax)*0.5), ayZ), camera);
                if (s.X > 0 && s.X < sw && s.Y > 0 && s.Y < sh)
                    Raylib.DrawText("Y (m)", (int)s.X - 36, (int)s.Y - 18, 14, new Color((byte)30,(byte)120,(byte)30,(byte)255));
            }

            // Z tick labels
            var zTicks = NiceTicks(zMin, zMax, 5);
            foreach (var tz in zTicks)
            {
                var s = Raylib.GetWorldToScreen(new Vector3(azX, azY, (float)tz), camera);
                if (s.X > 0 && s.X < sw && s.Y > 0 && s.Y < sh)
                {
                    string lbl = FormatTick(tz);
                    Raylib.DrawText(lbl, (int)s.X - 36, (int)s.Y - 6, 13, new Color((byte)40,(byte)40,(byte)180,(byte)230));
                }
            }
            // Z axis label
            {
                var s = Raylib.GetWorldToScreen(new Vector3(azX, azY, (float)((zMin+zMax)*0.5)), camera);
                if (s.X > 0 && s.X < sw && s.Y > 0 && s.Y < sh)
                    Raylib.DrawText("Z (m)", (int)s.X - 44, (int)s.Y - 6, 14, new Color((byte)30,(byte)30,(byte)160,(byte)255));
            }
        }

        // =========================================================================
        // Nice tick generator — like matplotlib's AutoLocator
        // =========================================================================
        private static List<double> NiceTicks(double lo, double hi, int maxCount)
        {
            var result = new List<double>();
            if (hi <= lo) { result.Add(lo); return result; }
            double range = hi - lo;
            double raw   = range / maxCount;
            double mag   = Math.Pow(10, Math.Floor(Math.Log10(raw)));
            double norm  = raw / mag;
            double step  = norm < 1.5 ? 1 : norm < 3 ? 2 : norm < 7 ? 5 : 10;
            step *= mag;
            double first = Math.Ceiling(lo / step) * step;
            for (double v = first; v <= hi + step * 0.01; v += step)
                result.Add(Math.Round(v, 6));
            return result;
        }

        private static string FormatTick(double v)
        {
            if (Math.Abs(v) >= 10)  return $"{v:F0}";
            if (Math.Abs(v) >= 1)   return $"{v:F1}";
            if (Math.Abs(v) >= 0.1) return $"{v:F2}";
            return $"{v:F3}";
        }
    }
}
