// =============================================================================
// RaylibPlotViewer.cs — Interactive 2D plot viewer using Raylib-cs
// Layouts mirror Python matplotlib exactly:
//   ShowSensorData   → 2 subplots: Gyro (top) + Acc+filtered+stationary (bottom)
//   ShowAccVelPos    → 1 window, 2 stacked subplots S1(top) + S2(bottom), sharex
//   ShowComparison   → 1 window, 2 stacked: XY (top) + Z-time (bottom)
//   ShowYZView       → separate window (Y vs Z plane)
//   ShowXZView       → separate window (X vs Z plane)
//   ShowPeakAnalysis → single panel
// NAVIGATION: ESC = close  |  for multi-page: N/→ next, P/← prev
// =============================================================================
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using Raylib_cs;
using RlColor = Raylib_cs.Color;

namespace GaitTracking.UI.Plots
{
    // -------------------------------------------------------------------------
    // Data types
    // -------------------------------------------------------------------------
    public record PlotSeries(double[] X, double[] Y, Color LineColor, string Label,
        float LineWidth = 1.5f, bool Dashed = false);

    public record PlotPanel(string Title, string XLabel, string YLabel,
        List<PlotSeries> Series, bool IsXY = false, bool ShowGrid = true);

    // -------------------------------------------------------------------------
    // Viewer
    // -------------------------------------------------------------------------
    public static class RaylibPlotViewer
    {
        // Matplotlib default colours
        public static readonly Color MplRed    = new(214,  39,  40, 255); // tab:red
        public static readonly Color MplGreen  = new( 44, 160,  44, 255); // tab:green
        public static readonly Color MplBlue   = new( 31, 119, 180, 255); // tab:blue
        public static readonly Color MplOrange = new(255, 127,  14, 255); // tab:orange
        public static readonly Color MplTeal   = new( 23, 190, 207, 255); // tab:cyan
        public static readonly Color MplBlack  = new( 30,  30,  30, 255);
        public static readonly Color MplGray   = new(128, 128, 128, 255);

        // =====================================================================
        // PUBLIC API — mirrors matplotlib figure calls in Python
        // =====================================================================

        /// <summary>
        /// 2 subplots: Gyro (top) + Acc + filtered + stationary (bottom).
        /// Mirrors Python fig_sensor1/fig_sensor2 (lines 133-176).
        /// </summary>
        public static void ShowSensorData(
            double[] time,
            double[] gyrX, double[] gyrY, double[] gyrZ,
            double[] accX, double[] accY, double[] accZ,
            double[] accMagFilt, bool[] stat,
            string sensorTitle)
        {
            int n = time.Length;
            double[] statF = stat.Take(n).Select(s => s ? 1.0 : 0.0).ToArray();

            var gyroPanel = new PlotPanel($"{sensorTitle} - Gyroscope",
                "Time (s)", "Angular velocity (°/s)",
                new List<PlotSeries>
                {
                    new(time, gyrX, MplRed,   "X"),
                    new(time, gyrY, MplGreen, "Y"),
                    new(time, gyrZ, MplBlue,  "Z"),
                });

            var accPanel = new PlotPanel($"{sensorTitle} - Accelerometer",
                "Time (s)", "Acceleration (g)",
                new List<PlotSeries>
                {
                    new(time, accX, MplRed,    "X"),
                    new(time, accY, MplGreen,  "Y"),
                    new(time, accZ, MplBlue,   "Z"),
                    new(time, accMagFilt.Take(n).ToArray(), MplBlack, "Filtered",
                        LineWidth: 1.0f, Dashed: true),
                    new(time, statF,           MplBlack, "Stationary", LineWidth: 2.0f),
                });

            ShowDoubleSubplot(gyroPanel, accPanel, sensorTitle, 1000, 600);
        }

        /// <summary>
        /// 1 window, 2 stacked subplots S1 (top) + S2 (bottom), sharex.
        /// Mirrors Python fig_acc, fig_vel, fig_pos (lines 955-1064 / 1300-1355).
        /// </summary>
        public static void ShowAccVelPos(
            double[] time,
            double[,] data1, double[,] data2, int N,
            string canal1, string canal2,
            string dataKind, string yLabel)
        {
            var s1 = BuildXyzPanel(time, data1, N, $"Sensor 1 ({canal1}) - {dataKind}", "Time (s)", yLabel);
            var s2 = BuildXyzPanel(time, data2, N, $"Sensor 2 ({canal2} - Left Foot) - {dataKind}", "Time (s)", yLabel);
            ShowDoubleSubplot(s1, s2, dataKind, 1000, 600);
        }

        /// <summary>
        /// Position plots exactly as Python: 1 window with S1 top + S2 bottom.
        /// </summary>
        public static void ShowPosition(
            double[] time,
            double[,] pos1, double[,] pos2, int N,
            string canal1, string canal2)
        {
            ShowAccVelPos(time, pos1, pos2, N, canal1, canal2, "Position", "Position (m)");
        }

        /// <summary>
        /// Comparison: 1 window with XY (top) + Z vs time (bottom).
        /// Mirrors Python fig_comp (lines 1067-1086 / same salto section).
        /// </summary>
        public static void ShowComparison(
            double[,] pos1, double[,] pos2,
            double[] timeVec, int N,
            string canal1, string canal2)
        {
            double[] x1=Seq(pos1,N,0),y1=Seq(pos1,N,1),z1=Seq(pos1,N,2);
            double[] x2=Seq(pos2,N,0),y2=Seq(pos2,N,1),z2=Seq(pos2,N,2);
            double[] t = timeVec.Take(N).ToArray();

            var xyPanel = new PlotPanel("Trajectory Comparison (X-Y Plane)",
                "X Position (m)", "Y Position (m)",
                new List<PlotSeries>
                {
                    new(x1, y1, MplOrange, $"{canal1} (Sensor 1)"),
                    new(x2, y2, MplGreen,  $"{canal2} (Sensor 2)"),
                }, IsXY: true, ShowGrid: true);

            var zPanel = new PlotPanel("Height Comparison (Z Axis)",
                "Time (s)", "Z Position (m)",
                new List<PlotSeries>
                {
                    new(t, z1, MplOrange, $"{canal1} Height"),
                    new(t, z2, MplGreen,  $"{canal2} Height"),
                }, ShowGrid: true);

            ShowDoubleSubplot(xyPanel, zPanel, "Position Comparison", 1000, 600);
        }

        /// <summary>Y vs Z plane. Mirrors Python fig_yz.</summary>
        public static void ShowYZView(
            double[,] pos1, double[,] pos2, int N, string canal1, string canal2)
        {
            double[] y1=Seq(pos1,N,1),z1=Seq(pos1,N,2);
            double[] y2=Seq(pos2,N,1),z2=Seq(pos2,N,2);
            var panel = new PlotPanel("Trajectory Comparison (Y-Z Plane)",
                "Y Position (m)", "Z Position (m)",
                new List<PlotSeries>
                {
                    new(y1, z1, MplOrange, $"{canal1} (Sensor 1)"),
                    new(y2, z2, MplGreen,  $"{canal2} (Sensor 2)"),
                }, IsXY: true, ShowGrid: true);
            ShowSinglePanel(panel, "Y vs Z View", 1000, 400);
        }

        /// <summary>X vs Z plane. Mirrors Python fig_xz.</summary>
        public static void ShowXZView(
            double[,] pos1, double[,] pos2, int N, string canal1, string canal2)
        {
            double[] x1=Seq(pos1,N,0),z1=Seq(pos1,N,2);
            double[] x2=Seq(pos2,N,0),z2=Seq(pos2,N,2);
            var panel = new PlotPanel("Trajectory Comparison (X-Z Plane)",
                "X Position (m)", "Z Position (m)",
                new List<PlotSeries>
                {
                    new(x1, z1, MplOrange, $"{canal1} (Sensor 1)"),
                    new(x2, z2, MplGreen,  $"{canal2} (Sensor 2)"),
                }, IsXY: true, ShowGrid: true);
            ShowSinglePanel(panel, "X vs Z View", 1000, 400);
        }

        /// <summary>Peak analysis panel (activity classifier).</summary>
        public static void ShowPeakAnalysis(
            double[] time, double[] accMag,
            double p99, double variance, string actividad)
        {
            var thX = new[]{ time[0], time[^1] };
            var thY = new[]{ p99, p99 };
            var panel = new PlotPanel(
                $"Activity: {actividad.ToUpper()}  |  P99={p99:F2}g  Var={variance:F2}",
                "Time (s)", "|a| (g)",
                new List<PlotSeries>
                {
                    new(time, accMag, MplBlue, "|acc|"),
                    new(thX,  thY,   MplRed,  $"P99={p99:F2}g"),
                });
            ShowSinglePanel(panel, "Peak Analysis", 1000, 380);
        }

        // =====================================================================
        // Window layouts
        // =====================================================================

        /// <summary>Single panel in its own window.</summary>
        public static void ShowSinglePanel(PlotPanel panel, string title, int w=1000, int h=400)
        {
            try
            {
                Raylib.SetConfigFlags(ConfigFlags.Msaa4xHint);
                Raylib.InitWindow(w, h, title);
                Raylib.SetTargetFPS(60);
                while (!Raylib.WindowShouldClose() && !Raylib.IsKeyPressed(KeyboardKey.Escape))
                {
                    Raylib.BeginDrawing();
                    Raylib.ClearBackground(new RlColor(248,248,252,255));
                    DrawPanel(panel, new Rectangle(55, 36, w-70, h-58), w);
                    Raylib.DrawText("ESC to close", 8, h-18, 12, new RlColor(160,160,160,255));
                    Raylib.EndDrawing();
                }
                Raylib.CloseWindow();
            }
            catch (Exception ex) { Console.WriteLine($"[Plot] {title}: {ex.Message}"); }
        }

        /// <summary>Two panels stacked vertically (top + bottom), sharex by synced X bounds.</summary>
        public static void ShowDoubleSubplot(
            PlotPanel top, PlotPanel bottom, string title, int w=1000, int h=600)
        {
            try
            {
                Raylib.SetConfigFlags(ConfigFlags.Msaa4xHint);
                Raylib.InitWindow(w, h, title);
                Raylib.SetTargetFPS(60);
                int pad = 36, gap = 8, lm = 58, rm = 14;
                int ph = (h - pad*2 - gap) / 2;
                var rectTop    = new Rectangle(lm, pad,          w-lm-rm, ph);
                var rectBottom = new Rectangle(lm, pad+ph+gap,   w-lm-rm, ph);
                while (!Raylib.WindowShouldClose() && !Raylib.IsKeyPressed(KeyboardKey.Escape))
                {
                    Raylib.BeginDrawing();
                    Raylib.ClearBackground(new RlColor(248,248,252,255));
                    DrawPanel(top,    rectTop,    w);
                    DrawPanel(bottom, rectBottom, w);
                    Raylib.DrawText("ESC to close", 8, h-18, 12, new RlColor(160,160,160,255));
                    Raylib.EndDrawing();
                }
                Raylib.CloseWindow();
            }
            catch (Exception ex) { Console.WriteLine($"[Plot] {title}: {ex.Message}"); }
        }

        // =====================================================================
        // Core panel renderer
        // =====================================================================
        private static void DrawPanel(PlotPanel panel, Rectangle rect, int winW)
        {
            int rx=(int)rect.X, ry=(int)rect.Y, rw=(int)rect.Width, rh=(int)rect.Height;

            // White background + border
            Raylib.DrawRectangle(rx, ry, rw, rh, RlColor.White);
            Raylib.DrawRectangleLines(rx, ry, rw, rh, new RlColor(210,210,220,255));

            if (panel.Series.Count == 0) return;

            // Data bounds
            double xMin=double.MaxValue, xMax=double.MinValue;
            double yMin=double.MaxValue, yMax=double.MinValue;
            foreach (var s in panel.Series)
            {
                int n = Math.Min(s.X.Length, s.Y.Length);
                for (int i=0;i<n;i++)
                {
                    if (double.IsFinite(s.X[i])){ if(s.X[i]<xMin)xMin=s.X[i]; if(s.X[i]>xMax)xMax=s.X[i]; }
                    if (double.IsFinite(s.Y[i])){ if(s.Y[i]<yMin)yMin=s.Y[i]; if(s.Y[i]>yMax)yMax=s.Y[i]; }
                }
            }
            if (!double.IsFinite(xMin)) return;
            double xSpan=Math.Max(xMax-xMin,1e-9), ySpan=Math.Max(yMax-yMin,1e-9);
            xMin-=xSpan*0.02; xMax+=xSpan*0.02;
            yMin-=ySpan*0.06; yMax+=ySpan*0.06;

            if (panel.ShowGrid) DrawGrid(rx,ry,rw,rh,xMin,xMax,yMin,yMax);

            foreach (var s in panel.Series)
                DrawSeries(s, rx,ry,rw,rh,xMin,xMax,yMin,yMax);

            // Title
            int tfs = Math.Max(10,Math.Min(13,rw/55));
            int tw  = Raylib.MeasureText(panel.Title, tfs);
            Raylib.DrawText(panel.Title, rx+rw/2-tw/2, ry+4, tfs, new RlColor(40,40,60,255));

            // X label
            int lfs = 10;
            int xlw = Raylib.MeasureText(panel.XLabel, lfs);
            Raylib.DrawText(panel.XLabel, rx+rw/2-xlw/2, ry+rh-lfs-2, lfs, new RlColor(90,90,110,255));

            // Legend
            DrawLegend(panel.Series, rx+rw-155, ry+6);
        }

        private static void DrawGrid(int rx,int ry,int rw,int rh,
            double xMin,double xMax,double yMin,double yMax)
        {
            const int LINES=5;
            var gc=new RlColor(230,230,240,255);
            var tc=new RlColor(110,110,130,255);
            int fs=9;
            for(int i=0;i<=LINES;i++)
            {
                float t=i/(float)LINES;
                int px=rx+(int)(t*rw);
                int py=ry+rh-(int)(t*rh);
                Raylib.DrawLine(px,ry,px,ry+rh,gc);
                Raylib.DrawLine(rx,py,rx+rw,py,gc);
                string xl=$"{xMin+t*(xMax-xMin):F2}";
                Raylib.DrawText(xl,px-Raylib.MeasureText(xl,fs)/2,ry+rh+2,fs,tc);
                string yl=$"{yMin+t*(yMax-yMin):F2}";
                Raylib.DrawText(yl,rx-Raylib.MeasureText(yl,fs)-2,py-fs/2,fs,tc);
            }
        }

        private static void DrawSeries(PlotSeries s,
            int rx,int ry,int rw,int rh,
            double xMin,double xMax,double yMin,double yMax)
        {
            int n=Math.Min(s.X.Length,s.Y.Length);
            if(n<2)return;
            int step=Math.Max(1,n/3000);
            for(int i=0;i+step<n;i+=step)
            {
                if(s.Dashed && (i/step)%4<2) continue; // dashed: skip every other pair
                if(!double.IsFinite(s.X[i])||!double.IsFinite(s.Y[i])) continue;
                if(!double.IsFinite(s.X[i+step])||!double.IsFinite(s.Y[i+step])) continue;
                float x0=MapX(s.X[i],    xMin,xMax,rx,rw);
                float y0=MapY(s.Y[i],    yMin,yMax,ry,rh);
                float x1=MapX(s.X[i+step],xMin,xMax,rx,rw);
                float y1=MapY(s.Y[i+step],yMin,yMax,ry,rh);
                Raylib.DrawLineEx(new Vector2(x0,y0),new Vector2(x1,y1),s.LineWidth,s.LineColor);
            }
        }

        private static void DrawLegend(List<PlotSeries> series, int lx, int ly)
        {
            int fs=10,pad=3,lineLen=16,lineH=fs+pad+3;
            int boxW=148, boxH=series.Count*lineH+pad*2;
            Raylib.DrawRectangle(lx,ly,boxW,boxH,new RlColor(255,255,255,210));
            Raylib.DrawRectangleLines(lx,ly,boxW,boxH,new RlColor(200,200,210,180));
            for(int i=0;i<series.Count;i++)
            {
                int y=ly+pad+i*lineH;
                Raylib.DrawLineEx(new Vector2(lx+pad,y+fs/2f),
                    new Vector2(lx+pad+lineLen,y+fs/2f),series[i].LineWidth+0.5f,series[i].LineColor);
                Raylib.DrawText(series[i].Label,lx+pad+lineLen+4,y,fs,new RlColor(40,40,40,255));
            }
        }

        // =====================================================================
        // Helpers
        // =====================================================================
        private static float MapX(double v,double mn,double mx,int rx,int rw)
            => rx+(float)((v-mn)/(mx-mn)*rw);
        private static float MapY(double v,double mn,double mx,int ry,int rh)
            => ry+rh-(float)((v-mn)/(mx-mn)*rh);

        private static double[] Seq(double[,] m,int N,int col)
            => Enumerable.Range(0,N).Select(i=>m[i,col]).ToArray();

        private static PlotPanel BuildXyzPanel(
            double[] t, double[,] data, int N,
            string title, string xLabel, string yLabel)
            => new(title, xLabel, yLabel, new List<PlotSeries>
            {
                new(t.Take(N).ToArray(), Seq(data,N,0), MplRed,   "X"),
                new(t.Take(N).ToArray(), Seq(data,N,1), MplGreen, "Y"),
                new(t.Take(N).ToArray(), Seq(data,N,2), MplBlue,  "Z"),
            });
    }
}
