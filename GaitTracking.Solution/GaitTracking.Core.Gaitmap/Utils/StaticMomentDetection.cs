// =============================================================================
// StaticMomentDetection.cs — Exact port of gaitmap/utils/static_moment_detection.py
// Implements find_static_samples (windowed L2-norm thresholding).
// =============================================================================
using System;
using System.Linq;
using MathNet.Numerics.Statistics;

namespace GaitTracking.Core.Gaitmap.Utils
{
    public static class StaticMomentDetection
    {
        public const double GRAV = 9.81;

        // -------------------------------------------------------------------------
        // SlidingWindowView — mirrors array_handling.sliding_window_view
        // Returns [nWindows, windowLength] array of indices (or values).
        // nan_padding=false → trailing incomplete windows discarded.
        // -------------------------------------------------------------------------
        public static double[][] SlidingWindowView(double[] signal, int windowLength, int overlap)
        {
            int step = windowLength - overlap;
            int nWindows = (signal.Length - windowLength) / step + 1;
            var windows = new double[nWindows][];
            for (int w = 0; w < nWindows; w++)
            {
                int start = w * step;
                windows[w] = new double[windowLength];
                Array.Copy(signal, start, windows[w], 0, windowLength);
            }
            return windows;
        }

        public static int[][] SlidingWindowViewIndices(int length, int windowLength, int overlap)
        {
            int step = windowLength - overlap;
            int nWindows = (length - windowLength) / step + 1;
            var windows = new int[nWindows][];
            for (int w = 0; w < nWindows; w++)
            {
                int start = w * step;
                windows[w] = new int[windowLength];
                for (int i = 0; i < windowLength; i++) windows[w][i] = start + i;
            }
            return windows;
        }

        // -------------------------------------------------------------------------
        // BoolFill — mirrors _bool_fill: scatter per-window bool results back to per-sample array
        // If any window covering sample i is static → sample i is static.
        // -------------------------------------------------------------------------
        private static bool[] BoolFill(int[][] windowedIndices, bool[][] isStatic, int length)
        {
            bool[] result = new bool[length];
            int nWindows = windowedIndices.Length;
            for (int w = 0; w < nWindows; w++)
                if (isStatic[w][0]) // isStatic per window = scalar broadcast
                    foreach (int idx in windowedIndices[w])
                        if (idx < length) result[idx] = true;
            return result;
        }

        // -------------------------------------------------------------------------
        // WindowApplyThreshold — mirrors _window_apply_threshold
        // -------------------------------------------------------------------------
        private static (bool[] perSample, int minIndex, double minValue) WindowApplyThreshold(
            double[] signal, int windowLength, int overlap,
            Func<double[], double> func, double threshold)
        {
            bool[] perSample = new bool[signal.Length];
            var winData  = SlidingWindowView(signal, windowLength, overlap);
            var winIdx   = SlidingWindowViewIndices(signal.Length, windowLength, overlap);
            int nWindows = winData.Length;

            double[] values = new double[nWindows];
            for (int w = 0; w < nWindows; w++) values[w] = func(winData[w]);

            // min velocity tracking
            int    minWin   = 0;
            double minVal   = values[0];
            for (int w = 1; w < nWindows; w++) if (values[w] < minVal) { minVal = values[w]; minWin = w; }
            int minIndex = winIdx[minWin][windowLength / 2];

            // fill per-sample result (logical OR across overlapping windows)
            bool[][] isStaticPerWindow = new bool[nWindows][];
            for (int w = 0; w < nWindows; w++)
                isStaticPerWindow[w] = new[] { values[w] <= threshold };

            perSample = BoolFill(winIdx, isStaticPerWindow, signal.Length);
            return (perSample, minIndex, minVal);
        }

        // -------------------------------------------------------------------------
        // FindStaticSamples — mirrors find_static_samples(signal Nx3, windowLength, threshold, metric, overlap)
        // signal: [N, 3]
        // -------------------------------------------------------------------------
        public static (bool[] perSample, int minIndex, double minValue) FindStaticSamples(
            double[,] signal, int windowLength, double inactiveSignalTh,
            string metric = "mean", int? overlap = null)
        {
            int N = signal.GetLength(0);
            if (signal.GetLength(1) != 3)
                throw new ArgumentException("Signal must be Nx3.");
            if (windowLength > N)
                throw new ArgumentException("Window must be <= signal length.");

            int ov = overlap ?? windowLength - 1;

            // Compute norm
            double[] signalNorm = new double[N];
            bool squaredMean = metric == "squared_mean";
            for (int i = 0; i < N; i++)
            {
                double norm = Math.Sqrt(signal[i,0]*signal[i,0]+signal[i,1]*signal[i,1]+signal[i,2]*signal[i,2]);
                signalNorm[i] = squaredMean ? norm * norm : norm;
            }

            string effectiveMetric = squaredMean ? "mean" : metric;

            Func<double[], double> func = effectiveMetric switch
            {
                "mean"     => arr => arr.Average(),
                "maximum"  => arr => arr.Max(),
                "median"   => arr => arr.OrderBy(x=>x).ElementAt(arr.Length/2),
                "variance" => arr => { double m=arr.Average(); return arr.Average(x=>(x-m)*(x-m)); },
                _          => throw new ArgumentException($"Unsupported metric: {metric}")
            };

            return WindowApplyThreshold(signalNorm, windowLength, ov, func, inactiveSignalTh);
        }

        // -------------------------------------------------------------------------
        // BoolArrayToStartEndArray — mirrors array_handling.bool_array_to_start_end_array
        // -------------------------------------------------------------------------
        public static int[,] BoolArrayToStartEndArray(bool[] arr)
        {
            var result = new System.Collections.Generic.List<(int, int)>();
            int N = arr.Length;
            bool inRegion = false;
            int start = 0;
            for (int i = 0; i < N; i++)
            {
                if (arr[i] && !inRegion) { start = i; inRegion = true; }
                else if (!arr[i] && inRegion) { result.Add((start, i)); inRegion = false; }
            }
            if (inRegion) result.Add((start, N));
            int[,] mat = new int[result.Count, 2];
            for (int i = 0; i < result.Count; i++) { mat[i,0]=result[i].Item1; mat[i,1]=result[i].Item2; }
            return mat;
        }
    }
}
