// =============================================================================
// OxyPlotService.cs — Exact port of ALL matplotlib subplot logic from ScriptTwoSensors.py
// Uses OxyPlot + OxyPlot.SkiaSharp (cross-platform PNG export).
// Mirrors Python: plt.subplots, axes sharing, plot(), scatter(), axvspan(),
//                 GridSpec layout for comparison_xy/z/yz/xz panels.
// =============================================================================
using System;
using System.Collections.Generic;
using System.Linq;
using OxyPlot;
using OxyPlot.Axes;
using OxyPlot.Series;
using OxyPlot.SkiaSharp;

namespace GaitTracking.UI.Plots
{
    public static class OxyPlotService
    {
        // =========================================================================
        // PlotSensorData — port of Python plot_sensor_data(data, canal, stat, freq)
        // Generates: {prefix}_gyro.png  (3 subplots gyr_x/y/z + stationary mask)
        //            {prefix}_acc.png   (3 subplots acc_x/y/z + stationary mask)
        // Mirrors matplotlib fig, axes = plt.subplots(3,1,figsize=(14,8),sharex=True)
        // =========================================================================
        public static void PlotSensorData(
            double[] time,
            double[] gyrX, double[] gyrY, double[] gyrZ,
            double[] accX, double[] accY, double[] accZ,
            bool[]   stat,
            string   sensorTitle,
            string   prefix,
            string   outputDir = ".")
        {
            // ---- Gyroscope subplots ----
            var gyrModel = BuildTripleSubplot(
                time,
                new[] { gyrX, gyrY, gyrZ },
                new[] { "gyr_x (°/s)", "gyr_y (°/s)", "gyr_z (°/s)" },
                new[] { HexColor("#E74C3C"), HexColor("#27AE60"), HexColor("#2980B9") },
                stat,
                $"{sensorTitle} — Gyroscope",
                "Time (s)",
                "°/s"
            );
            ExportPng(gyrModel, System.IO.Path.Combine(outputDir, $"{prefix}_gyro.png"), 1400, 720);

            // ---- Accelerometer subplots ----
            var accModel = BuildTripleSubplot(
                time,
                new[] { accX, accY, accZ },
                new[] { "acc_x (g)", "acc_y (g)", "acc_z (g)" },
                new[] { HexColor("#E74C3C"), HexColor("#27AE60"), HexColor("#2980B9") },
                stat,
                $"{sensorTitle} — Accelerometer",
                "Time (s)",
                "g"
            );
            ExportPng(accModel, System.IO.Path.Combine(outputDir, $"{prefix}_acc.png"), 1400, 720);

            Console.WriteLine($"Saved: {prefix}_gyro.png, {prefix}_acc.png");
        }

        // =========================================================================
        // PlotTrajectoryXyz — port of Python subplot(3,1) for acc/vel/pos
        // Generates: {fname}.png with X(orange), Y(green), Z(blue) lines
        // =========================================================================
        public static void PlotTrajectoryXyz(
            double[] time,
            double[,] data,
            int N,
            string title,
            string yLabel,
            string fname,
            string outputDir = ".")
        {
            double[] x = Enumerable.Range(0,N).Select(i=>data[i,0]).ToArray();
            double[] y = Enumerable.Range(0,N).Select(i=>data[i,1]).ToArray();
            double[] z = Enumerable.Range(0,N).Select(i=>data[i,2]).ToArray();

            var model = new PlotModel { Title = title, Background = OxyColors.White };
            model.Axes.Add(new LinearAxis { Position = AxisPosition.Bottom, Title = "Time (s)", MajorGridlineStyle = LineStyle.Dot, MajorGridlineColor = HexColor("#DDDDDD") });
            model.Axes.Add(new LinearAxis { Position = AxisPosition.Left,   Title = yLabel,     MajorGridlineStyle = LineStyle.Dot, MajorGridlineColor = HexColor("#DDDDDD") });

            model.Series.Add(BuildLineSeries(time, x, "#E74C3C", "X", N));
            model.Series.Add(BuildLineSeries(time, y, "#27AE60", "Y", N));
            model.Series.Add(BuildLineSeries(time, z, "#2980B9", "Z", N));

            model.IsLegendVisible = true;
            model.Legends.Add(new OxyPlot.Legends.Legend { LegendPosition = OxyPlot.Legends.LegendPosition.TopRight });

            ExportPng(model, System.IO.Path.Combine(outputDir, $"{fname}.png"), 1400, 420);
            Console.WriteLine($"Saved: {fname}.png");
        }

        // =========================================================================
        // PlotComparison — port of Python "4-panel comparison" figure
        // Generates: comparison_xy.png, comparison_z.png, comparison_yz.png, comparison_xz.png
        // Mirrors Python fig.add_subplot(2,2,...) layout
        // =========================================================================
        public static void PlotComparison(
            double[,] pos1, double[,] pos2,
            double[] timeVec, int N,
            string canal1, string canal2,
            string outputDir = ".")
        {
            double[] x1=Enumerable.Range(0,N).Select(i=>pos1[i,0]).ToArray();
            double[] y1=Enumerable.Range(0,N).Select(i=>pos1[i,1]).ToArray();
            double[] z1=Enumerable.Range(0,N).Select(i=>pos1[i,2]).ToArray();
            double[] x2=Enumerable.Range(0,N).Select(i=>pos2[i,0]).ToArray();
            double[] y2=Enumerable.Range(0,N).Select(i=>pos2[i,1]).ToArray();
            double[] z2=Enumerable.Range(0,N).Select(i=>pos2[i,2]).ToArray();

            // ---- XY trajectory ----
            var mXY = new PlotModel { Title = "Trajectory Comparison (X-Y plane)", Background = OxyColors.White };
            mXY.Axes.Add(new LinearAxis { Position = AxisPosition.Bottom, Title = "X (m)", MajorGridlineStyle = LineStyle.Dot, MajorGridlineColor = HexColor("#DDDDDD") });
            mXY.Axes.Add(new LinearAxis { Position = AxisPosition.Left,   Title = "Y (m)", MajorGridlineStyle = LineStyle.Dot, MajorGridlineColor = HexColor("#DDDDDD") });
            mXY.Series.Add(BuildXySeries(x1, y1, "#E67E22", $"{canal1} (Sensor 1)"));
            mXY.Series.Add(BuildXySeries(x2, y2, "#1ABC9C", $"{canal2} (Sensor 2)"));
            mXY.IsLegendVisible = true;
            mXY.Legends.Add(new OxyPlot.Legends.Legend { LegendPosition = OxyPlot.Legends.LegendPosition.TopLeft });
            ExportPng(mXY, System.IO.Path.Combine(outputDir, "comparison_xy.png"), 1200, 600);

            // ---- Z vs Time ----
            var mZ = new PlotModel { Title = "Height Comparison (Z vs Time)", Background = OxyColors.White };
            mZ.Axes.Add(new LinearAxis { Position = AxisPosition.Bottom, Title = "Time (s)",   MajorGridlineStyle = LineStyle.Dot, MajorGridlineColor = HexColor("#DDDDDD") });
            mZ.Axes.Add(new LinearAxis { Position = AxisPosition.Left,   Title = "Z (m)", MajorGridlineStyle = LineStyle.Dot, MajorGridlineColor = HexColor("#DDDDDD") });
            mZ.Series.Add(BuildLineSeries(timeVec, z1, "#E67E22", $"{canal1}", N));
            mZ.Series.Add(BuildLineSeries(timeVec, z2, "#1ABC9C", $"{canal2}", N));
            mZ.IsLegendVisible = true;
            mZ.Legends.Add(new OxyPlot.Legends.Legend { LegendPosition = OxyPlot.Legends.LegendPosition.TopRight });
            ExportPng(mZ, System.IO.Path.Combine(outputDir, "comparison_z.png"), 1200, 420);

            // ---- YZ plane ----
            var mYZ = new PlotModel { Title = "Y-Z Plane", Background = OxyColors.White };
            mYZ.Axes.Add(new LinearAxis { Position = AxisPosition.Bottom, Title = "Y (m)", MajorGridlineStyle = LineStyle.Dot, MajorGridlineColor = HexColor("#DDDDDD") });
            mYZ.Axes.Add(new LinearAxis { Position = AxisPosition.Left,   Title = "Z (m)", MajorGridlineStyle = LineStyle.Dot, MajorGridlineColor = HexColor("#DDDDDD") });
            mYZ.Series.Add(BuildXySeries(y1, z1, "#E67E22", canal1));
            mYZ.Series.Add(BuildXySeries(y2, z2, "#1ABC9C", canal2));
            mYZ.IsLegendVisible = true;
            mYZ.Legends.Add(new OxyPlot.Legends.Legend());
            ExportPng(mYZ, System.IO.Path.Combine(outputDir, "comparison_yz.png"), 1200, 420);

            // ---- XZ plane ----
            var mXZ = new PlotModel { Title = "X-Z Plane", Background = OxyColors.White };
            mXZ.Axes.Add(new LinearAxis { Position = AxisPosition.Bottom, Title = "X (m)", MajorGridlineStyle = LineStyle.Dot, MajorGridlineColor = HexColor("#DDDDDD") });
            mXZ.Axes.Add(new LinearAxis { Position = AxisPosition.Left,   Title = "Z (m)", MajorGridlineStyle = LineStyle.Dot, MajorGridlineColor = HexColor("#DDDDDD") });
            mXZ.Series.Add(BuildXySeries(x1, z1, "#E67E22", canal1));
            mXZ.Series.Add(BuildXySeries(x2, z2, "#1ABC9C", canal2));
            mXZ.IsLegendVisible = true;
            mXZ.Legends.Add(new OxyPlot.Legends.Legend());
            ExportPng(mXZ, System.IO.Path.Combine(outputDir, "comparison_xz.png"), 1200, 420);

            Console.WriteLine("Saved: comparison_xy.png, comparison_z.png, comparison_yz.png, comparison_xz.png");
        }

        // =========================================================================
        // PlotPeakAnalysis — port of Python peak/activity classification figure
        // Mirrors plot_picos_actividad() in ScriptTwoSensors.py
        // =========================================================================
        public static void PlotPeakAnalysis(
            double[] time, double[] accMag,
            double peakPct99, double varEnergy,
            string actividad,
            string outputDir = ".")
        {
            var model = new PlotModel
            {
                Title = $"Activity Classification: {actividad.ToUpper()}  |  Peak 99%={peakPct99:F2}g  Variance={varEnergy:F2}",
                Background = OxyColors.White
            };
            model.Axes.Add(new LinearAxis { Position = AxisPosition.Bottom, Title = "Time (s)",       MajorGridlineStyle = LineStyle.Dot, MajorGridlineColor = HexColor("#DDDDDD") });
            model.Axes.Add(new LinearAxis { Position = AxisPosition.Left,   Title = "|a| (g)",         MajorGridlineStyle = LineStyle.Dot, MajorGridlineColor = HexColor("#DDDDDD") });

            // Acc magnitude line
            var s = new LineSeries { Color = HexColor("#2980B9"), StrokeThickness = 1, Title = "|acc|" };
            for (int i = 0; i < Math.Min(time.Length, accMag.Length); i++) s.Points.Add(new DataPoint(time[i], accMag[i]));
            model.Series.Add(s);

            // Percentile threshold line
            var thLine = new LineSeries { Color = HexColor("#E74C3C"), StrokeThickness = 1.5, LineStyle = LineStyle.Dash, Title = $"P99={peakPct99:F2}g" };
            thLine.Points.Add(new DataPoint(time[0], peakPct99));
            thLine.Points.Add(new DataPoint(time[^1], peakPct99));
            model.Series.Add(thLine);

            model.IsLegendVisible = true;
            model.Legends.Add(new OxyPlot.Legends.Legend { LegendPosition = OxyPlot.Legends.LegendPosition.TopRight });

            ExportPng(model, System.IO.Path.Combine(outputDir, "peak_analysis.png"), 1400, 350);
            Console.WriteLine("Saved: peak_analysis.png");
        }

        // =========================================================================
        // Private helpers
        // =========================================================================

        /// <summary>
        /// Build triple-stacked subplot model (3 rows, shared X axis).
        /// Mirrors: fig, axes = plt.subplots(3,1,figsize=(14,8),sharex=True)
        /// OxyPlot doesn't natively support multi-panel with shared axis,
        /// so we render three independent axes as a stacked layout via padding.
        /// </summary>
        private static PlotModel BuildTripleSubplot(
            double[] time, double[][] signals, string[] signalLabels,
            OxyColor[] colors, bool[] stat, string title, string xLabel, string yLabel)
        {
            // Use a single PlotModel with 3 separate Y-axes (inner axes with StartPosition/EndPosition)
            var model = new PlotModel { Title = title, Background = OxyColors.White, TitleFontSize = 13 };

            // Shared time axis (bottom)
            model.Axes.Add(new LinearAxis
            {
                Position = AxisPosition.Bottom,
                Title = xLabel,
                MajorGridlineStyle = LineStyle.Dot,
                MajorGridlineColor = HexColor("#DDDDDD"),
                Key = "time"
            });

            // Three Y axes stacked vertically (StartPosition/EndPosition divide 0..1)
            double[] starts = { 0.0, 1.0/3, 2.0/3 };
            double[] ends   = { 1.0/3, 2.0/3, 1.0 };

            for (int row = 0; row < 3; row++)
            {
                string yKey = $"y{row}";
                model.Axes.Add(new LinearAxis
                {
                    Position      = AxisPosition.Left,
                    StartPosition = starts[row],
                    EndPosition   = ends[row],
                    Title         = signalLabels[row],
                    TitleFontSize = 10,
                    Key           = yKey,
                    MajorGridlineStyle = LineStyle.Dot,
                    MajorGridlineColor = HexColor("#DDDDDD")
                });

                // Signal line
                var ls = new LineSeries
                {
                    Color = colors[row], StrokeThickness = 1,
                    Title = signalLabels[row],
                    XAxisKey = "time", YAxisKey = yKey
                };
                int n = Math.Min(time.Length, signals[row].Length);
                for (int i = 0; i < n; i++) ls.Points.Add(new DataPoint(time[i], signals[row][i]));
                model.Series.Add(ls);

                // Stationary overlay (axvspan equivalent via AreaSeries)
                AddStationarySpans(model, time, stat, yKey, signals[row]);
            }

            return model;
        }

        private static void AddStationarySpans(PlotModel model, double[] time, bool[] stat, string yKey, double[] signal)
        {
            if (stat == null || stat.Length == 0) return;
            double sMin = signal.Min() - Math.Abs(signal.Max() - signal.Min()) * 0.1;
            double sMax = signal.Max() + Math.Abs(signal.Max() - signal.Min()) * 0.1;
            bool inSpan = false;
            int spanStart = 0;
            for (int i = 0; i <= Math.Min(time.Length, stat.Length); i++)
            {
                bool s = i < stat.Length && stat[i];
                if (s && !inSpan) { spanStart = i; inSpan = true; }
                else if (!s && inSpan)
                {
                    var area = new AreaSeries
                    {
                        XAxisKey = "time", YAxisKey = yKey,
                        Color = OxyColor.FromAColor(40, OxyColors.Gray),
                        Fill  = OxyColor.FromAColor(40, OxyColors.Gray),
                        StrokeThickness = 0
                    };
                    area.Points.Add(new DataPoint(time[spanStart], sMin));
                    area.Points.Add(new DataPoint(time[i-1], sMin));
                    area.Points2.Add(new DataPoint(time[spanStart], sMax));
                    area.Points2.Add(new DataPoint(time[i-1], sMax));
                    model.Series.Add(area);
                    inSpan = false;
                }
            }
        }

        private static LineSeries BuildLineSeries(double[] x, double[] y, string hexColor, string title, int n)
        {
            var s = new LineSeries { Color = HexColor(hexColor), StrokeThickness = 1.4, Title = title };
            for (int i = 0; i < Math.Min(n, Math.Min(x.Length, y.Length)); i++)
                s.Points.Add(new DataPoint(x[i], y[i]));
            return s;
        }

        private static LineSeries BuildXySeries(double[] x, double[] y, string hexColor, string title)
        {
            var s = new LineSeries { Color = HexColor(hexColor), StrokeThickness = 1.8, Title = title };
            int n = Math.Min(x.Length, y.Length);
            for (int i = 0; i < n; i++) s.Points.Add(new DataPoint(x[i], y[i]));
            return s;
        }

        // OxyColor.Parse("#RRGGBB") is the correct API in OxyPlot 2.2
        private static OxyColor HexColor(string hex) => OxyColor.Parse(hex);

        private static void ExportPng(PlotModel model, string path, int width, int height)
        {
            using var stream = System.IO.File.Create(path);
            var exporter = new PngExporter { Width = width, Height = height };
            exporter.Export(model, stream);
        }
    }
}
