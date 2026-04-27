// =============================================================================
// NormZuptDetector.cs — Exact port of gaitmap/zupt_detection/_moving_window_zupt_detector.py
// Classes: NormZuptDetector, AredZuptDetector
// =============================================================================
using System;
using System.Collections.Generic;
using GaitTracking.Core.Gaitmap.Utils;

namespace GaitTracking.Core.Gaitmap.ZuptDetection
{
    /// <summary>
    /// Port of NormZuptDetector — sliding window on acc or gyr norm.
    /// Default: sensor="gyr", windowLength=0.15s, overlap=0.5, metric="mean", threshold=15.
    /// </summary>
    public class NormZuptDetector
    {
        // ---- Parameters (match Python defaults exactly) ----
        public string Sensor { get; set; }                   = "gyr";
        public double WindowLengthS { get; set; }            = 0.15;
        public double? WindowOverlap { get; set; }           = 0.5;
        public int? WindowOverlapSamplesParam { get; set; }  = null;
        public string Metric { get; set; }                   = "mean";
        public double InactiveSignalThreshold { get; set; }  = 15.0;

        // ---- Results ----
        public bool[]  PerSampleZupts  { get; private set; } = Array.Empty<bool>();
        public int[,]  Zupts           { get; private set; } = new int[0, 2];
        public int     WindowLengthSamples  { get; private set; }
        public int     WindowOverlapSamples { get; private set; }
        public int     MinVelIndex     { get; private set; }
        public double  MinVelValue     { get; private set; } = double.NaN;

        // ---- Input state ----
        public double[,]? Data          { get; private set; }
        public double     SamplingRateHz { get; private set; }

        public NormZuptDetector() { }

        public NormZuptDetector(
            string sensor = "gyr",
            double windowLengthS = 0.15,
            double? windowOverlap = 0.5,
            int? windowOverlapSamplesParam = null,
            string metric = "mean",
            double inactiveSignalThreshold = 15.0)
        {
            Sensor = sensor;
            WindowLengthS = windowLengthS;
            WindowOverlap = windowOverlap;
            WindowOverlapSamplesParam = windowOverlapSamplesParam;
            Metric = metric;
            InactiveSignalThreshold = inactiveSignalThreshold;
        }

        /// <summary>
        /// Detect ZUPT regions.
        /// data: [N, 6] columns: acc_x, acc_y, acc_z, gyr_x, gyr_y, gyr_z.
        /// OR [N, 3] if sensor slice already selected.
        /// </summary>
        public NormZuptDetector Detect(double[,] data, double samplingRateHz, int[]? strideEventList = null)
        {
            Data = data;
            SamplingRateHz = samplingRateHz;

            // Validate and compute window length / overlap
            (WindowLengthSamples, WindowOverlapSamples) = ValidateWindow(
                WindowLengthS, WindowOverlap, WindowOverlapSamplesParam, samplingRateHz);

            // Extract sensor columns [acc=0..2, gyr=3..5]
            int N = data.GetLength(0);
            int cols = data.GetLength(1);
            double[,] sensorData;

            if (cols == 3)
            {
                sensorData = data;
            }
            else if (cols >= 6)
            {
                // acc = cols 0-2, gyr = cols 3-5
                int colStart = Sensor == "acc" ? 0 : 3;
                sensorData = new double[N, 3];
                for (int i = 0; i < N; i++)
                    for (int c = 0; c < 3; c++)
                        sensorData[i, c] = data[i, colStart + c];
            }
            else
            {
                sensorData = data;
            }

            (PerSampleZupts, MinVelIndex, MinVelValue) = StaticMomentDetection.FindStaticSamples(
                sensorData, WindowLengthSamples, InactiveSignalThreshold, Metric, WindowOverlapSamples);

            // Python: if min_vel_value_ > threshold → nan
            if (MinVelValue > InactiveSignalThreshold)
                MinVelValue = double.NaN;

            // Build start/end table
            Zupts = StaticMomentDetection.BoolArrayToStartEndArray(PerSampleZupts);

            return this;
        }

        // -------------------------------------------------------------------------
        // _validate_window — mirrors Python _validate_window exactly
        // -------------------------------------------------------------------------
        public static (int windowLengthSamples, int windowOverlapSamples) ValidateWindow(
            double windowLengthS, double? windowOverlap, int? windowOverlapSamplesIn, double samplingRateHz)
        {
            int windowLength = (int)Math.Round(samplingRateHz * windowLengthS);
            if (windowLength < 3)
                throw new ArgumentException(
                    $"Effective window size < 3 samples (fs={samplingRateHz}, wlen={windowLengthS}).");

            // Exactly one of windowOverlap or windowOverlapSamples must be set
            if (windowOverlap.HasValue && windowOverlapSamplesIn.HasValue)
                throw new ArgumentException("Specify either WindowOverlap or WindowOverlapSamples, not both.");
            if (!windowOverlap.HasValue && !windowOverlapSamplesIn.HasValue)
                throw new ArgumentException("One of WindowOverlap or WindowOverlapSamples must be specified.");

            int overlapSamples;
            if (windowOverlap.HasValue)
            {
                double ov = windowOverlap.Value;
                if (ov < 0 || ov >= 1)
                    throw new ArgumentException("WindowOverlap must be 0 <= overlap < 1.");
                overlapSamples = (int)Math.Round(windowLength * ov);
                if (overlapSamples == windowLength)
                    throw new ArgumentException("Effective overlap == window length after rounding.");
            }
            else
            {
                int ov = windowOverlapSamplesIn!.Value;
                if (ov < 0) ov = windowLength + ov; // negative = windowLength + ov
                if (ov < 0 || ov >= windowLength)
                    throw new ArgumentException("WindowOverlapSamples out of range.");
                overlapSamples = ov;
            }
            return (windowLength, overlapSamples);
        }

        // Deep-clone for use in RtsKalman (mirrors Python .clone())
        public NormZuptDetector Clone() => new NormZuptDetector(
            Sensor, WindowLengthS, WindowOverlap, WindowOverlapSamplesParam,
            Metric, InactiveSignalThreshold);
    }

    // -------------------------------------------------------------------------
    // AredZuptDetector — subclass with different defaults (squared_mean, overlap=-1)
    // Port of AredZuptDetector in _moving_window_zupt_detector.py
    // -------------------------------------------------------------------------
    public class AredZuptDetector : NormZuptDetector
    {
        public AredZuptDetector(
            string sensor = "gyr",
            double windowLengthS = 0.15,
            double? windowOverlap = null,
            int? windowOverlapSamplesParam = -1,
            string metric = "squared_mean",
            double inactiveSignalThreshold = 180.0)
            : base(sensor, windowLengthS, windowOverlap, windowOverlapSamplesParam, metric, inactiveSignalThreshold) { }
    }
}
