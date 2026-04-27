// =============================================================================
// GaitmapPipeline.cs — Exact port of process_trajectory() from ScriptTwoSensors.py
// Salto block  (lines 529-581): RamppEventDetection, RtsKalman default params
// Correr block (lines 293-384): gyro-peak valleys, umbral, Z-ramp correction
// =============================================================================
using System;
using System.Collections.Generic;
using System.Linq;
using GaitTracking.Core.Gaitmap.EventDetection;
using GaitTracking.Core.Gaitmap.Preprocessing;
using GaitTracking.Core.Gaitmap.TrajectoryReconstruction;
using GaitTracking.Core.Gaitmap.ZuptDetection;
using GaitTracking.Core.Signal;

namespace GaitTracking.App
{
    public static class GaitmapPipeline
    {
        // -------------------------------------------------------------------------
        // ProcessTrajectory — exact port of process_trajectory() in Python
        //
        // Python salto block (lines 529-581):
        //   ed = RamppEventDetection()
        //   ed.detect(data, stride_list, sampling_rate_hz)
        //   trajectory = RtsKalman()
        //   if tipo_actividad in ['marcha','correr']:
        //       window_length_s = max(0.05, 2.0/fs)  # correr
        //       window_length_s = max(0.05, 3.01/fs) # marcha
        //   elif sampling_rate < 100:
        //       window_length_s = max(0.05, 4.0/fs)
        //   # NOTE: for salto at 100Hz, window_length_s is NOT changed (stays 0.05)
        //   trajectory.estimate(data, stride_event_list, sampling_rate_hz)
        //   pos[:, 2] = maximum(pos[:, 2], 0.0)
        // -------------------------------------------------------------------------
        // =====================================================================
        // ProcessTrajectory — exact port of process_trajectory() in Python
        //
        // Python has THREE separate blocks:
        // 1. actividad=='correr' (any freq):  lines 201-435
        //      → if freq<100: find_peaks + Z-ramp + umbral=20, window=max(0.04,3.01/fs)
        //      → if freq==100: falls to else block below (no find_peaks)
        //
        // 2. actividad=='salto': lines 437-624  → RamppEventDetection, default window=0.05
        //
        // 3. else + freq_str=='100': lines 626-812
        //      → RamppEventDetection, window=max(0.05, 2.0/fs), no Z-ramp
        //
        // The C# caller sets tipoActividad and passes freqStr to select the right path.
        // =====================================================================
        public static (double[,] pos, double[,] quats) ProcessTrajectory(
            double[,] imuData, double samplingRateHz, string tipoActividad = "salto",
            double umbral = 34.0, string freqStr = "100")
        {
            int N = imuData.GetLength(0);
            var strideList = new List<(int start, int end)> { (0, N - 1) };

            int[] valles = Array.Empty<int>();
            double windowLenS;
            bool applyZRamp = false;

            // =================================================================
            // SELECT BRANCH — mirrors Python conditional structure exactly
            // =================================================================

            if (tipoActividad == "correr")
            {
                // ─── CORRER @ 50Hz (Python lines 293-384) ───────────────────
                // find_peaks(-gyr_mag_filt, distance=0.25s, prominence=0.1)
                double[] gyrMag = new double[N];
                for (int i = 0; i < N; i++)
                    gyrMag[i] = Math.Sqrt(
                        imuData[i,3]*imuData[i,3] +
                        imuData[i,4]*imuData[i,4] +
                        imuData[i,5]*imuData[i,5]);

                // butter(2, 5/nyq, 'low') + filtfilt
                double[] gyrMagFilt = Butterworth.FiltFilt(
                    Butterworth.Butter(2, 2.0 * 5.0 / samplingRateHz, "low").b,
                    Butterworth.Butter(2, 2.0 * 5.0 / samplingRateHz, "low").a,
                    gyrMag);

                int minDist = (int)(samplingRateHz * 0.25);
                valles = FindValleys(gyrMagFilt, minDist, prominence: 0.1);

                // window = max(0.04, 3.01/fs) — Python line 326
                windowLenS = Math.Max(0.04, 3.01 / samplingRateHz);
                // umbral stays at 20.0 (passed in from caller)
                applyZRamp = true;
            }
            else if (tipoActividad == "salto")
            {
                // ─── SALTO (Python lines 529-581) ───────────────────────────
                // RamppEventDetection, default window=0.05, threshold=34.0
                var ed = new RamppEventDetection();
                ed.Detect(imuData, strideList, samplingRateHz);

                // Python salto block: window unchanged if fs==100
                // else: window=max(0.05, 4.0/fs)
                windowLenS = samplingRateHz >= 100.0 ? 0.05 : Math.Max(0.05, 4.0 / samplingRateHz);
                umbral = 34.0;
            }
            else
            {
                // ─── else + freq_str=='100' (Python lines 626-812) ──────────
                // Covers: correr@100Hz, marcha@100Hz via the 100Hz block
                // window = max(0.05, 2.0/fs) for correr, max(0.05,3.01/fs) for marcha
                // Python lines 737-742:
                //   if tipo_actividad in ['marcha','correr']:
                //       min = 2.0/fs (correr) or 3.01/fs (marcha)
                //       window = max(0.05, min)
                //   elif fs < 100: window = max(0.05, 4.0/fs)
                var ed = new RamppEventDetection();
                ed.Detect(imuData, strideList, samplingRateHz);

                if (tipoActividad == "correr")
                    windowLenS = Math.Max(0.05, 2.0 / samplingRateHz);
                else if (tipoActividad == "marcha")
                    windowLenS = Math.Max(0.05, 3.01 / samplingRateHz);
                else if (samplingRateHz < 100.0)
                    windowLenS = Math.Max(0.05, 4.0 / samplingRateHz);
                else
                    windowLenS = 0.05;

                umbral = 34.0; // no threshold change in this block
            }

            // =====================================================================
            // RTS Kalman
            // =====================================================================
            var trajectory = new RtsKalman
            {
                ZuptDetector = new NormZuptDetector(
                    "gyr", windowLenS, 0.5, null, "maximum", umbral)
            };

            trajectory.Estimate(imuData, samplingRateHz);
            var result = trajectory.Result!;

            double[,] pos    = result.Position;
            double[,] oriRaw = result.Orientation;
            int outLen = pos.GetLength(0);

            // =====================================================================
            // Z ramp correction — ONLY for correr@50Hz (Python lines 358-370)
            // =====================================================================
            if (applyZRamp && valles.Length > 1)
            {
                for (int vi = 0; vi < valles.Length - 1; vi++)
                {
                    int si = valles[vi], ei = valles[vi + 1];
                    int nSamples = ei - si;
                    if (nSamples > 0)
                    {
                        double zSi = pos[si, 2], zEi = pos[ei, 2];
                        // np.linspace(zSi, zEi, nSamples, endpoint=False)
                        for (int k = 0; k < nSamples; k++)
                            if (si + k < outLen)
                                pos[si + k, 2] -= zSi + (zEi - zSi) * k / nSamples;
                    }
                }
                // edges
                if (valles[0] < outLen)
                {
                    double zv0 = pos[valles[0], 2];
                    for (int i = 0; i < valles[0] && i < outLen; i++) pos[i, 2] -= zv0;
                }
                if (valles[^1] < outLen)
                {
                    double zvLast = pos[valles[^1], 2];
                    for (int i = valles[^1]; i < outLen; i++) pos[i, 2] -= zvLast;
                }
            }

            // pos[:, 2] = maximum(pos[:, 2], 0.0)
            for (int i = 0; i < outLen; i++) pos[i, 2] = Math.Max(0.0, pos[i, 2]);

            // Normalise quaternions
            double[,] quats = new double[outLen, 4];
            for (int i = 0; i < outLen; i++)
            {
                double nx = oriRaw[i,0], ny = oriRaw[i,1], nz = oriRaw[i,2], nw = oriRaw[i,3];
                double norm = Math.Sqrt(nx*nx + ny*ny + nz*nz + nw*nw);
                if (norm < 1e-12) norm = 1.0;
                quats[i,0] = nx/norm; quats[i,1] = ny/norm;
                quats[i,2] = nz/norm; quats[i,3] = nw/norm;
            }

            return (pos, quats);
        }


        // -------------------------------------------------------------------------
        // ApplyPcaAlignment — Python: PcaAlignment(target_axis="y", pca_plane_axis=("gyr_x","gyr_y"))
        // -------------------------------------------------------------------------
        public static double[,] ApplyPcaAlignment(double[,] bodyFrame)
        {
            var pca = new PcaAlignment("y", ("gyr_x", "gyr_y"));
            pca.Align(bodyFrame);
            return pca.AlignedData_;
        }

        // -------------------------------------------------------------------------
        // FindValleys — scipy.signal.find_peaks(-signal, distance, prominence)
        // -------------------------------------------------------------------------
        private static int[] FindValleys(double[] signal, int minDist, double prominence)
        {
            int N = signal.Length;
            var candidates = new List<int>();
            for (int i = 1; i < N - 1; i++)
                if (signal[i] < signal[i-1] && signal[i] < signal[i+1])
                    candidates.Add(i);

            var prominent = new List<int>();
            foreach (int c in candidates)
            {
                double leftPeak  = Enumerable.Range(0, c).Select(i => signal[i]).DefaultIfEmpty(signal[c]).Max();
                double rightPeak = Enumerable.Range(c+1, N-c-1).Select(i => signal[i]).DefaultIfEmpty(signal[c]).Max();
                double prom = Math.Min(leftPeak, rightPeak) - signal[c];
                if (prom >= prominence) prominent.Add(c);
            }

            var filtered = new List<int>();
            foreach (int c in prominent.OrderBy(x => signal[x]))
                if (filtered.Count == 0 || filtered.All(f => Math.Abs(f - c) >= minDist))
                    filtered.Add(c);

            return filtered.OrderBy(x => x).ToArray();
        }
    }
}
