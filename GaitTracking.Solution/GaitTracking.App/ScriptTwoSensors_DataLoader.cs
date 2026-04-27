// ScriptTwoSensors_DataLoader.cs
// Port of the data loading and stationary detection logic from ScriptTwoSensors.py
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using GaitTracking.Core.Signal;
using MathNet.Numerics;

namespace GaitTracking.App
{
    public static class ScriptTwoSensorsDataLoader
    {
        public const int N_BIAS_SAMPLES = 20;

        // -------------------------------------------------------------------------
        // LoadTopLevelData — mirrors Python lines 64-107 (top-level data load)
        // RAW gyro (no bias removal), acc handling exactly as Python:
        //   50Hz has_id2=true  → acc = id1+id2 (no /9.81), gyr = id1 raw
        //   50Hz has_id2=false → acc = id1/9.81, gyr = id1 raw
        //   100Hz              → acc = all rows, gyr = all rows raw
        // Used for: plots, stationary detection, AHRS path.
        // -------------------------------------------------------------------------
        public static (double[] accX, double[] accY, double[] accZ,
                       double[] gyrX, double[] gyrY, double[] gyrZ,
                       bool hasId2)
            LoadTopLevelData(string filePath, string sensorName, double fsVal)
        {
            var allLines = File.ReadAllLines(filePath);
            var headers  = allLines[1].Split(';');

            int iCanal  = Array.IndexOf(headers, "canal");
            int iId     = Array.IndexOf(headers, "id");
            int iSample = Array.IndexOf(headers, "sample");
            int iGirX   = Array.IndexOf(headers, "rawGirX");
            int iGirY   = Array.IndexOf(headers, "rawGirY");
            int iGirZ   = Array.IndexOf(headers, "rawGirZ");
            int iAccX   = Array.IndexOf(headers, "rawAccX");
            int iAccY   = Array.IndexOf(headers, "rawAccY");
            int iAccZ   = Array.IndexOf(headers, "rawAccZ");

            double P(string s) => double.Parse(s.Trim().Replace(",", "."), CultureInfo.InvariantCulture);

            var dataRows = allLines.Skip(2)
                .Select(l => l.Split(';'))
                .Where(p => p.Length > Math.Max(iCanal, iId))
                .ToList();

            var id1 = dataRows.Where(p => p[iCanal].Trim() == sensorName && p[iId].Trim() == "1").ToList();
            var id2 = dataRows.Where(p => p[iCanal].Trim() == sensorName && p[iId].Trim() == "2").ToList();
            bool hasId2 = id2.Count > 0;

            if (!hasId2)
            {
                // Python lines 73-76 / 88-90: acc = id1/9.81, gyr = id1 raw
                return (
                    id1.Select(r => P(r[iAccX]) / 9.81).ToArray(),
                    id1.Select(r => P(r[iAccY]) / 9.81).ToArray(),
                    id1.Select(r => P(r[iAccZ]) / 9.81).ToArray(),
                    id1.Select(r => P(r[iGirX])).ToArray(),
                    id1.Select(r => P(r[iGirY])).ToArray(),
                    id1.Select(r => P(r[iGirZ])).ToArray(),
                    false);
            }

            // has_id2=True — Python lines 69-72 / 84-86: acc = id1+id2 (NOT /9.81), gyr = id1 raw
            var s1Dict = id1.ToDictionary(r => r[iSample].Trim(), r => r);
            var s2Dict = id2.ToDictionary(r => r[iSample].Trim(), r => r);
            var common = s1Dict.Keys.Intersect(s2Dict.Keys).OrderBy(k => k).ToList();

            if (common.Count == 0)
            {
                return (
                    id1.Select(r => P(r[iAccX])).ToArray(),
                    id1.Select(r => P(r[iAccY])).ToArray(),
                    id1.Select(r => P(r[iAccZ])).ToArray(),
                    id1.Select(r => P(r[iGirX])).ToArray(),
                    id1.Select(r => P(r[iGirY])).ToArray(),
                    id1.Select(r => P(r[iGirZ])).ToArray(),
                    true);
            }

            return (
                common.Select(k => P(s1Dict[k][iAccX]) + P(s2Dict[k][iAccX])).ToArray(),
                common.Select(k => P(s1Dict[k][iAccY]) + P(s2Dict[k][iAccY])).ToArray(),
                common.Select(k => P(s1Dict[k][iAccZ]) + P(s2Dict[k][iAccZ])).ToArray(),
                common.Select(k => P(s1Dict[k][iGirX])).ToArray(),
                common.Select(k => P(s1Dict[k][iGirY])).ToArray(),
                common.Select(k => P(s1Dict[k][iGirZ])).ToArray(),
                true);
        }

        // mirrors Python load_imu_data(filepath, sensor_name)
        // Returns (accPa, accMl, accSi, gyrPa, gyrMl, gyrSi) arrays
        public static (double[] accPa, double[] accMl, double[] accSi,
                       double[] gyrPa, double[] gyrMl, double[] gyrSi)
            LoadImuData(string filePath, string sensorName, double fsVal)
        {
            var allLines = File.ReadAllLines(filePath);
            var headers = allLines[1].Split(';');

            int iCanal  = Array.IndexOf(headers, "canal");
            int iId     = Array.IndexOf(headers, "id");
            int iSample = Array.IndexOf(headers, "sample");
            int iGirX   = Array.IndexOf(headers, "rawGirX");
            int iGirY   = Array.IndexOf(headers, "rawGirY");
            int iGirZ   = Array.IndexOf(headers, "rawGirZ");
            int iAccX   = Array.IndexOf(headers, "rawAccX");
            int iAccY   = Array.IndexOf(headers, "rawAccY");
            int iAccZ   = Array.IndexOf(headers, "rawAccZ");

            double P(string s) => double.Parse(s.Trim().Replace(",", "."), CultureInfo.InvariantCulture);

            var dataRows = allLines.Skip(2)
                .Select(l => l.Split(';'))
                .Where(p => p.Length > Math.Max(iCanal, iId))
                .ToList();

            if (fsVal < 100.0)
            {
                var id1 = dataRows.Where(p => p[iCanal].Trim() == sensorName && p[iId].Trim() == "1").ToList();
                var id2 = dataRows.Where(p => p[iCanal].Trim() == sensorName && p[iId].Trim() == "2").ToList();

                if (id2.Count == 0)
                {
                    // Bias removal on gyro
                    double bx = id1.Take(N_BIAS_SAMPLES).Average(r => P(r[iGirX]));
                    double by = id1.Take(N_BIAS_SAMPLES).Average(r => P(r[iGirY]));
                    double bz = id1.Take(N_BIAS_SAMPLES).Average(r => P(r[iGirZ]));

                    return (
                        id1.Select(r => P(r[iAccX])).ToArray(),
                        id1.Select(r => P(r[iAccY])).ToArray(),
                        id1.Select(r => P(r[iAccZ])).ToArray(),
                        id1.Select(r => P(r[iGirX]) - bx).ToArray(),
                        id1.Select(r => P(r[iGirY]) - by).ToArray(),
                        id1.Select(r => P(r[iGirZ]) - bz).ToArray());
                }

                // Bias on id1 gyro
                double bx1 = id1.Take(N_BIAS_SAMPLES).Average(r => P(r[iGirX]));
                double by1 = id1.Take(N_BIAS_SAMPLES).Average(r => P(r[iGirY]));
                double bz1 = id1.Take(N_BIAS_SAMPLES).Average(r => P(r[iGirZ]));

                // Align by sample index
                var s1Dict = id1.ToDictionary(r => r[iSample].Trim(), r => r);
                var s2Dict = id2.ToDictionary(r => r[iSample].Trim(), r => r);
                var common = s1Dict.Keys.Intersect(s2Dict.Keys).OrderBy(k => k).ToList();

                if (common.Count == 0)
                {
                    return (
                        id1.Select(r => P(r[iAccX])).ToArray(),
                        id1.Select(r => P(r[iAccY])).ToArray(),
                        id1.Select(r => P(r[iAccZ])).ToArray(),
                        id1.Select(r => P(r[iGirX]) - bx1).ToArray(),
                        id1.Select(r => P(r[iGirY]) - by1).ToArray(),
                        id1.Select(r => P(r[iGirZ]) - bz1).ToArray());
                }

                return (
                    common.Select(k => P(s1Dict[k][iAccX]) + P(s2Dict[k][iAccX])).ToArray(),
                    common.Select(k => P(s1Dict[k][iAccY]) + P(s2Dict[k][iAccY])).ToArray(),
                    common.Select(k => P(s1Dict[k][iAccZ]) + P(s2Dict[k][iAccZ])).ToArray(),
                    common.Select(k => P(s1Dict[k][iGirX]) - bx1).ToArray(),
                    common.Select(k => P(s1Dict[k][iGirY]) - by1).ToArray(),
                    common.Select(k => P(s1Dict[k][iGirZ]) - bz1).ToArray());
            }
            else
            {
                // fs >= 100 Hz
                var sensor = dataRows.Where(p => p[iCanal].Trim() == sensorName).ToList();
                if (sensor.Count == 0)
                    return (Array.Empty<double>(), Array.Empty<double>(), Array.Empty<double>(),
                            Array.Empty<double>(), Array.Empty<double>(), Array.Empty<double>());

                double bx = sensor.Take(N_BIAS_SAMPLES).Average(r => P(r[iGirX]));
                double by = sensor.Take(N_BIAS_SAMPLES).Average(r => P(r[iGirY]));
                double bz = sensor.Take(N_BIAS_SAMPLES).Average(r => P(r[iGirZ]));

                return (
                    sensor.Select(r => P(r[iAccX])).ToArray(),
                    sensor.Select(r => P(r[iAccY])).ToArray(),
                    sensor.Select(r => P(r[iAccZ])).ToArray(),
                    sensor.Select(r => P(r[iGirX]) - bx).ToArray(),
                    sensor.Select(r => P(r[iGirY]) - by).ToArray(),
                    sensor.Select(r => P(r[iGirZ]) - bz).ToArray());
            }
        }

        // mirrors Python stationary detection (HP+LP filter, thresholds)
        public static bool[] DetectStationary(
            double[] accX, double[] accY, double[] accZ,
            double samplePeriod,
            double hpCutOff = 0.001, double lpCutOff = 15.0,
            double magThresh = 0.2, double minMag = 0.6, double maxMag = 1.4)
        {
            int N = accX.Length;
            double[] accMag = new double[N];
            for (int i = 0; i < N; i++)
                accMag[i] = Math.Sqrt(accX[i]*accX[i] + accY[i]*accY[i] + accZ[i]*accZ[i]);

            double fs = 1.0 / samplePeriod;
            var (bHp, aHp) = Butterworth.Butter(1, (2.0 * hpCutOff) / fs, "high");
            double[] filt = Butterworth.FiltFilt(bHp, aHp, accMag);
            for (int i = 0; i < N; i++) filt[i] = Math.Abs(filt[i]);

            var (bLp, aLp) = Butterworth.Butter(1, (2.0 * lpCutOff) / fs, "low");
            filt = Butterworth.FiltFilt(bLp, aLp, filt);

            bool[] stat = new bool[N];
            for (int i = 0; i < N; i++)
                stat[i] = filt[i] < magThresh && accMag[i] > minMag && accMag[i] < maxMag;

            return stat;
        }

        /// <summary>
        /// Returns the filtered acc magnitude (HP 0.001 Hz + LP 15 Hz + abs).
        /// Mirrors Python lines 115-123 — used to draw the 'Filtered' line in sensor plots.
        /// </summary>
        public static double[] ComputeAccMagFilt(
            double[] accX, double[] accY, double[] accZ,
            double samplePeriod,
            double hpCutOff = 0.001, double lpCutOff = 15.0)
        {
            int N = accX.Length;
            double[] accMag = new double[N];
            for (int i = 0; i < N; i++)
                accMag[i] = Math.Sqrt(accX[i]*accX[i] + accY[i]*accY[i] + accZ[i]*accZ[i]);

            double fs = 1.0 / samplePeriod;
            var (bHp, aHp) = Butterworth.Butter(1, (2.0 * hpCutOff) / fs, "high");
            double[] filt = Butterworth.FiltFilt(bHp, aHp, accMag);
            for (int i = 0; i < N; i++) filt[i] = Math.Abs(filt[i]);

            var (bLp, aLp) = Butterworth.Butter(1, (2.0 * lpCutOff) / fs, "low");
            return Butterworth.FiltFilt(bLp, aLp, filt);
        }

        // Activity classifier — mirrors Python heuristics
        public static string ClassifyActivity(double[] accMag, string freqStr)
        {
            double accPeak    = Percentile(accMag, 99);
            double energiaSenal = Variance(accMag);

            Console.WriteLine($"Pico de Aceleración (99%): {accPeak:F2} g");
            Console.WriteLine($"Energía (Varianza): {energiaSenal:F2}");

            string actividad;
            if (accPeak > 4.65 || energiaSenal > 2.0)
                actividad = "salto";
            else if (accPeak > 2.7 || energiaSenal > 0.6)
                actividad = (freqStr == "50") ? "marcha" : "correr";
            else
                actividad = "marcha";

            Console.WriteLine($"-> Actividad Detectada: {actividad.ToUpper()}");
            return actividad;
        }

        // Velocity drift removal — matches Python ZUPT logic
        public static double[,] RemoveDriftVelocity(double[,] vel, bool[] stationary)
        {
            int N = vel.GetLength(0);
            double[,] velDrift = new double[N, 3];

            int[] diff = new int[N];
            for (int i = 1; i < N; i++)
                diff[i] = (stationary[i] ? 1 : 0) - (stationary[i-1] ? 1 : 0);

            var starts = new List<int>();
            var ends   = new List<int>();
            for (int i = 0; i < N; i++)
            {
                if (diff[i] == -1) starts.Add(i);
                if (diff[i] ==  1) ends.Add(i);
            }
            if (!stationary[0])   starts.Insert(0, 0);
            if (!stationary[N-1]) ends.Add(N);

            for (int i = 0; i < ends.Count; i++)
            {
                int si = i < starts.Count ? starts[i] : 0;
                int ei = ends[i]; if (ei > N) ei = N;
                int len = ei - si; if (len <= 0) continue;

                double[] driftRate = new double[3];
                for (int c = 0; c < 3; c++)
                    driftRate[c] = vel[ei-1, c] / len;

                for (int k = 0; k < len; k++)
                    for (int c = 0; c < 3; c++)
                        velDrift[si+k, c] = (k+1) * driftRate[c];
            }

            double[,] result = new double[N, 3];
            for (int i = 0; i < N; i++)
                for (int c = 0; c < 3; c++)
                    result[i, c] = vel[i, c] - velDrift[i, c];

            return result;
        }

        // Z-drift correction (linspace ramp) — matches Python lines 899-913
        public static void CorrectZDrift(double[,] pos, List<int> starts, List<int> ends)
        {
            int N = pos.GetLength(0);
            for (int i = 0; i < ends.Count; i++)
            {
                int si = i < starts.Count ? starts[i] : 0;
                int ei = ends[i]; if (ei > N) ei = N;
                int len = ei - si; if (len <= 0) continue;

                double deltaZ = pos[ei-1, 2] - pos[si, 2];
                for (int k = 0; k < len; k++)
                    pos[si+k, 2] -= (len == 1 ? deltaZ : deltaZ * k / (len - 1.0));

                if (ei < N)
                    for (int k = ei; k < N; k++)
                        pos[k, 2] -= deltaZ;
            }
        }

        // helpers
        public static double Percentile(double[] data, double p)
        {
            var sorted = (double[])data.Clone(); Array.Sort(sorted);
            double idx = (p / 100.0) * (sorted.Length - 1);
            int lo = (int)idx; int hi = Math.Min(lo + 1, sorted.Length - 1);
            return sorted[lo] + (idx - lo) * (sorted[hi] - sorted[lo]);
        }

        /// <summary>Convenience alias: Percentile(data, 99).</summary>
        public static double Percentile99(double[] data) => Percentile(data, 99);

        public static double Variance(double[] data)
        {
            double mean = data.Average();
            return data.Average(x => (x - mean) * (x - mean));
        }

        /// <summary>Convenience alias: Variance(data).</summary>
        public static double ComputeVariance(double[] data) => Variance(data);

        // PCA yaw angle — mirrors Python calcular_yaw_pca / calcular_angulo_tendencia
        public static double CalcYawPca(double[,] pos)
        {
            int N = pos.GetLength(0);
            double mx = 0, my = 0;
            for (int i = 0; i < N; i++) { mx += pos[i, 0]; my += pos[i, 1]; }
            mx /= N; my /= N;

            double c00 = 0, c01 = 0, c11 = 0;
            for (int i = 0; i < N; i++)
            {
                double dx = pos[i, 0] - mx, dy = pos[i, 1] - my;
                c00 += dx * dx; c01 += dx * dy; c11 += dy * dy;
            }
            c00 /= N; c01 /= N; c11 /= N;

            // Robust 2x2 principal eigenvector angle via Mohr's circle / Covariance formula
            double theta = 0.5 * Math.Atan2(2 * c01, c00 - c11);
            double vx = Math.Cos(theta);
            double vy = Math.Sin(theta);

            // Ensure same direction as net advance
            double advX = pos[N-1, 0] - pos[0, 0];
            double advY = pos[N-1, 1] - pos[0, 1];
            if (vx * advX + vy * advY < 0) { vx = -vx; vy = -vy; }

            return Math.Atan2(vy, vx);
        }

        // Polynomial detrending (barriga) — mirrors Python polyfit/polyval logic
        public static double[] PolyDetrend(double[] xNorm, double[] yValues, int degree = 3)
        {
            // Numerically stable polynomial fit using MathNet.Numerics
            // Returns the "belly-corrected" Y (y - curve + restoration_line)
            int N = xNorm.Length;
            double[] coefs = Fit.Polynomial(xNorm, yValues, degree);
            double[] curve = xNorm.Select(x => Polynomial.Evaluate(x, coefs)).ToArray();
            double[] resto = xNorm.Select(x => curve[0] + (curve[N-1] - curve[0]) * x).ToArray();
            return yValues.Zip(curve, (y, c) => y - c).Zip(resto, (d, r) => d + r).ToArray();
        }

        // Get stationary start/end lists
        public static (List<int> starts, List<int> ends) GetStationaryBounds(bool[] stat)
        {
            int N = stat.Length;
            int[] diff = new int[N];
            for (int i = 1; i < N; i++) diff[i] = (stat[i] ? 1 : 0) - (stat[i-1] ? 1 : 0);
            var starts = new List<int>(); var ends = new List<int>();
            for (int i = 0; i < N; i++) { if (diff[i] == -1) starts.Add(i); if (diff[i] == 1) ends.Add(i); }
            if (!stat[0]) starts.Insert(0, 0);
            if (!stat[N-1]) ends.Add(N);
            return (starts, ends);
        }
    }
}
