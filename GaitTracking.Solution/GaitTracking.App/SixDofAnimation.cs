// =============================================================================
// SixDofAnimation.cs — Exact line-by-line port of SixDofAnimation.py
// Uses Raylib-cs for 3D rendering (replaces matplotlib Axes3D).
// =============================================================================
using System;
using Raylib_cs;
using System.Numerics;

namespace GaitTracking.App
{
    public static class SixDofAnimation
    {
        /// <summary>
        /// Mirrors Python SixDofAnimation(p, R, fs, SamplePlotFreq, Trail, View, AxisLength, ...).
        /// p: posPlot [N,3], R: rotation matrices [3,3,N], fs: sample rate.
        /// spinArray: azimuth angle per frame (replaces View column_stack spin).
        /// </summary>
        public static void Run(
            double[,] p,
            double[,,] R,
            double fs,
            int samplePlotFreq = 2,
            double[]? spinArray = null,
            string trail = "All",
            double axisLength = 0.1,
            string xlabel = "X (m)",
            string ylabel = "Y (m)",
            string zlabel = "Z (m)",
            string title  = "6DOF Animation")
        {
            int numSamples     = p.GetLength(0);
            int numPlotSamples = (numSamples + samplePlotFreq - 1) / samplePlotFreq;

            // Scale axis vectors (R * AxisLength)
            double escala = (fs == 50.0) ? 0.25 : 1.0;
            double scaledAxis = axisLength * escala;

            // -------------------------------------------------------------------------
            // Raylib window setup
            // -------------------------------------------------------------------------
            Raylib.SetConfigFlags(ConfigFlags.Msaa4xHint);
            Raylib.InitWindow(1200, 900, $"6DOF Animation — {title}");
            Raylib.SetTargetFPS((int)Math.Round(fs / samplePlotFreq));

            Camera3D camera = new Camera3D
            {
                Position   = new Vector3(3f, 3f, 2f),
                Target     = new Vector3(0f, 0f, 0f),
                Up         = new Vector3(0f, 0f, 1f),
                FovY       = 45f,
                Projection = CameraProjection.Perspective
            };

            int currentSample = 0;   // which down-sampled frame we're at
            bool paused = false;

            // Trail: store drawn positions
            var trailPositions = new System.Collections.Generic.List<Vector3>();
            var trailX = new System.Collections.Generic.List<Vector3[]>(); // axis end-points

            // Dynamic limits
            float xMin = (float)p[0, 0], xMax = (float)p[0, 0];
            float yMin = (float)p[0, 1], yMax = (float)p[0, 1];
            float zMin = (float)p[0, 2], zMax = (float)p[0, 2];

            while (!Raylib.WindowShouldClose())
            {
                // ---- Update ----
                if (Raylib.IsKeyPressed(KeyboardKey.Space)) paused = !paused;
                if (Raylib.IsKeyDown(KeyboardKey.Right) && currentSample < numPlotSamples - 1)
                    currentSample = Math.Min(currentSample + 5, numPlotSamples - 1);
                if (Raylib.IsKeyDown(KeyboardKey.Left) && currentSample > 0)
                    currentSample = Math.Max(currentSample - 5, 0);

                if (!paused && currentSample < numPlotSamples - 1)
                    currentSample++;

                int si = Math.Min(currentSample * samplePlotFreq, numSamples - 1);

                // Current position
                Vector3 origin = new Vector3((float)p[si, 0], (float)p[si, 1], (float)p[si, 2]);

                // Compute camera spin (azimuth from spinArray)
                double azimuthDeg = spinArray != null ? spinArray[Math.Min(si, spinArray.Length - 1)] : 30.0;
                double azimuthRad = azimuthDeg * Math.PI / 180.0;
                double elevRad    = 10.0 * Math.PI / 180.0;
                float camDist = 3.0f;
                camera.Position = origin + new Vector3(
                    camDist * (float)(Math.Cos(elevRad) * Math.Cos(azimuthRad)),
                    camDist * (float)(Math.Cos(elevRad) * Math.Sin(azimuthRad)),
                    camDist * (float)Math.Sin(elevRad));
                camera.Target = origin;

                // Axis vectors from R[0..2, 0..2, si] * scaledAxis
                Vector3 xAxis = new Vector3(
                    (float)(R[0, 0, si] * scaledAxis),
                    (float)(R[1, 0, si] * scaledAxis),
                    (float)(R[2, 0, si] * scaledAxis));
                Vector3 yAxis = new Vector3(
                    (float)(R[0, 1, si] * scaledAxis),
                    (float)(R[1, 1, si] * scaledAxis),
                    (float)(R[2, 1, si] * scaledAxis));
                Vector3 zAxis = new Vector3(
                    (float)(R[0, 2, si] * scaledAxis),
                    (float)(R[1, 2, si] * scaledAxis),
                    (float)(R[2, 2, si] * scaledAxis));

                // Update dynamic limits
                xMin = Math.Min(xMin, origin.X); xMax = Math.Max(xMax, origin.X);
                yMin = Math.Min(yMin, origin.Y); yMax = Math.Max(yMax, origin.Y);
                zMin = Math.Min(zMin, origin.Z); zMax = Math.Max(zMax, origin.Z);

                // Append trail point
                if (trail == "DotsOnly" || trail == "All")
                    trailPositions.Add(origin);

                // ---- Draw ----
                Raylib.BeginDrawing();
                Raylib.ClearBackground(Raylib_cs.Color.RayWhite);

                Raylib.BeginMode3D(camera);
                Raylib.DrawGrid(20, 0.5f);

                // Draw trail line (gray, continuous)
                if (trail == "All" && trailPositions.Count > 1)
                {
                    for (int k = 1; k < trailPositions.Count; k++)
                        Raylib.DrawLine3D(trailPositions[k-1], trailPositions[k], Raylib_cs.Color.Gray);
                }

                // Draw dot at each trail position
                if ((trail == "DotsOnly" || trail == "All") && trailPositions.Count > 0)
                {
                    for (int k = 0; k < trailPositions.Count; k++)
                        Raylib.DrawSphere(trailPositions[k], 0.012f, Raylib_cs.Color.Gold);
                }

                // Draw current sensor frame axes (X=red, Y=green, Z=blue)
                if (trail == "All")
                {
                    // Draw all historical axis vectors at 30% opacity (approximated)
                    for (int k = 0; k < trailPositions.Count; k++)
                    {
                        int histSi = Math.Min(k * samplePlotFreq, numSamples - 1);
                        Vector3 hOrigin = trailPositions[k];
                        Raylib.DrawLine3D(hOrigin,
                            hOrigin + new Vector3((float)(R[0,0,histSi]*scaledAxis),(float)(R[1,0,histSi]*scaledAxis),(float)(R[2,0,histSi]*scaledAxis)),
                            Raylib_cs.Color.Red);
                        Raylib.DrawLine3D(hOrigin,
                            hOrigin + new Vector3((float)(R[0,1,histSi]*scaledAxis),(float)(R[1,1,histSi]*scaledAxis),(float)(R[2,1,histSi]*scaledAxis)),
                            Raylib_cs.Color.Green);
                        Raylib.DrawLine3D(hOrigin,
                            hOrigin + new Vector3((float)(R[0,2,histSi]*scaledAxis),(float)(R[1,2,histSi]*scaledAxis),(float)(R[2,2,histSi]*scaledAxis)),
                            Raylib_cs.Color.Blue);
                    }
                }
                else
                {
                    // Only current frame axes
                    Raylib.DrawLine3D(origin, origin + xAxis, Raylib_cs.Color.Red);
                    Raylib.DrawLine3D(origin, origin + yAxis, Raylib_cs.Color.Green);
                    Raylib.DrawLine3D(origin, origin + zAxis, Raylib_cs.Color.Blue);
                }

                // Current position marker
                Raylib.DrawSphere(origin, 0.025f, Raylib_cs.Color.Yellow);

                Raylib.EndMode3D();

                // HUD text
                int sampleNum = 1 + currentSample * samplePlotFreq;
                string titleText = string.IsNullOrEmpty(title)
                    ? $"Sample {sampleNum} of {numSamples}"
                    : $"{title} (Sample {sampleNum} of {numSamples})";
                Raylib.DrawText(titleText, 10, 10, 20, Raylib_cs.Color.DarkGray);
                Raylib.DrawText($"{xlabel}  {ylabel}  {zlabel}", 10, 36, 16, Raylib_cs.Color.DarkGray);
                Raylib.DrawText("Space: Pause | ←→: Skip frames", 10, 58, 16, Raylib_cs.Color.DarkGray);

                Raylib.EndDrawing();
            }

            Raylib.CloseWindow();
        }
    }
}
