// =============================================================================
// Script.cs — Exact line-by-line port of Script.py
// Single-sensor AHRS-based trajectory (Mahony filter + ZUPT drift removal).
// =============================================================================
using System;
using System.Globalization;
using System.IO;
using System.Linq;
using GaitTracking.Core.Ahrs;
using GaitTracking.Core.Quaternions;
using GaitTracking.Core.XimuMatlabLibrary;
using ScottPlot;
using Raylib_cs;
using System.Numerics;

namespace GaitTracking.App
{
    public static class Script
    {
        public static void Run()
        {
            // -------------------------------------------------------------------------
            // Select dataset (comment in/out) — mirrors Python
            // -------------------------------------------------------------------------
            string filePath = "/Users/amc/Documents/Gaitmap3/datasets/caminata 10 m Aza_20260204_120349_tem2.txt";
            double startTime = 0;
            double stopTime  = 10000;

            // -------------------------------------------------------------------------
            // Import data
            // -------------------------------------------------------------------------
            double samplePeriod;
            string freqStr;
            double[] timeVec, gyrX, gyrY, gyrZ, accX, accY, accZ;

            if (filePath.EndsWith(".txt"))
            {
                // Default 100 Hz, read header
                samplePeriod = 1.0 / 100.0;
                freqStr = "100";
                try
                {
                    string firstLine = File.ReadLines(filePath).First().Trim();
                    if (firstLine.Contains("Frecuencia"))
                    {
                        string freqVal = firstLine.Split(';')[1].Replace(",", ".");
                        Console.WriteLine(freqVal);
                        samplePeriod = 1.0 / double.Parse(freqVal, CultureInfo.InvariantCulture);
                        freqStr = freqVal;
                    }
                }
                catch (Exception e)
                {
                    Console.WriteLine($"Warning: Could not read Frecuencia. Using default 100 Hz. ({e.Message})");
                }

                // Read CSV — sep=';', decimal=','
                var allLines = File.ReadAllLines(filePath);
                var headers  = allLines[1].Split(';');

                // Find column indices (mirrors Python df[...])
                int idxCanal  = Array.IndexOf(headers, "canal");
                int idxId     = Array.IndexOf(headers, "id");
                int idxGirX   = Array.IndexOf(headers, "rawGirX");
                int idxGirY   = Array.IndexOf(headers, "rawGirY");
                int idxGirZ   = Array.IndexOf(headers, "rawGirZ");
                int idxAccX   = Array.IndexOf(headers, "rawAccX");
                int idxAccY   = Array.IndexOf(headers, "rawAccY");
                int idxAccZ   = Array.IndexOf(headers, "rawAccZ");

                // Filter canal == 'Mov' AND id == 1  (df_id1)
                var rows_id1 = allLines.Skip(2)
                    .Select(l => l.Split(';'))
                    .Where(p => p.Length > Math.Max(idxCanal, idxId)
                                && p[idxCanal].Trim() == "Mov"
                                && p[idxId].Trim() == "1")
                    .ToList();

                int nSamples = rows_id1.Count;

                timeVec = new double[nSamples];
                gyrX    = new double[nSamples];
                gyrY    = new double[nSamples];
                gyrZ    = new double[nSamples];
                accX    = new double[nSamples];
                accY    = new double[nSamples];
                accZ    = new double[nSamples];

                double ParseD(string s) =>
                    double.Parse(s.Trim().Replace(",", "."), CultureInfo.InvariantCulture);

                for (int i = 0; i < nSamples; i++)
                {
                    var p = rows_id1[i];
                    timeVec[i] = i * samplePeriod;
                    gyrX[i] = ParseD(p[idxGirX]);
                    gyrY[i] = ParseD(p[idxGirY]);
                    gyrZ[i] = ParseD(p[idxGirZ]);
                    // accX = rawAccX / 9.81  (Script.py line 71)
                    accX[i] = ParseD(p[idxAccX]) / 9.81;
                    accY[i] = ParseD(p[idxAccY]) / 9.81;
                    accZ[i] = ParseD(p[idxAccZ]) / 9.91;  // Note: /9.91 on Z matches Script.py line 73
                }
            }
            else
            {
                samplePeriod = 1.0 / 256.0;
                freqStr = "256";
                var xIMUdata = new XIMUdataClass(filePath, "InertialMagneticSampleRate", 1.0 / samplePeriod);
                var cal = xIMUdata.CalInertialAndMagneticData!;
                timeVec = cal.Time;
                gyrX = cal.GyroscopeX;
                gyrY = cal.GyroscopeY;
                gyrZ = cal.GyroscopeZ;
                accX = cal.AccelerometerX;
                accY = cal.AccelerometerY;
                accZ = cal.AccelerometerZ;
            }

            // -------------------------------------------------------------------------
            // Manually frame data  (indexSel = where time >= startTime & <= stopTime)
            // -------------------------------------------------------------------------
            var indexSel = Enumerable.Range(0, timeVec.Length)
                .Where(i => timeVec[i] >= startTime && timeVec[i] <= stopTime)
                .ToArray();

            timeVec = indexSel.Select(i => timeVec[i]).ToArray();
            gyrX    = indexSel.Select(i => gyrX[i]).ToArray();
            gyrY    = indexSel.Select(i => gyrY[i]).ToArray();
            gyrZ    = indexSel.Select(i => gyrZ[i]).ToArray();
            accX    = indexSel.Select(i => accX[i]).ToArray();
            accY    = indexSel.Select(i => accY[i]).ToArray();
            accZ    = indexSel.Select(i => accZ[i]).ToArray();

            int N = timeVec.Length;

            // -------------------------------------------------------------------------
            // Detect stationary periods
            // -------------------------------------------------------------------------
            // acc_mag = sqrt(accX^2 + accY^2 + accZ^2)
            double[] accMag = new double[N];
            for (int i = 0; i < N; i++)
                accMag[i] = Math.Sqrt(accX[i]*accX[i] + accY[i]*accY[i] + accZ[i]*accZ[i]);

            // HP filter  filtCutOff=0.01
            double filtCutOff = 0.01;
            var (bHp, aHp) = GaitTracking.Core.Signal.Butterworth.Butter(1, (2.0 * filtCutOff) / (1.0 / samplePeriod), "high");
            double[] accMagFilt = GaitTracking.Core.Signal.Butterworth.FiltFilt(bHp, aHp, accMag);

            // abs()
            for (int i = 0; i < N; i++)
                accMagFilt[i] = Math.Abs(accMagFilt[i]);

            // LP filter  filtCutOff=5
            filtCutOff = 5.0;
            var (bLp, aLp) = GaitTracking.Core.Signal.Butterworth.Butter(1, (2.0 * filtCutOff) / (1.0 / samplePeriod), "low");
            accMagFilt = GaitTracking.Core.Signal.Butterworth.FiltFilt(bLp, aLp, accMagFilt);

            Console.WriteLine("accMagFilt sample (first 5):");
            for (int i = 0; i < Math.Min(5, N); i++)
                Console.WriteLine($"  [{i}] = {accMagFilt[i]}");

            // stationary = accMagFilt < 0.5
            bool[] stationary = accMagFilt.Select(v => v < 0.5).ToArray();

            // -------------------------------------------------------------------------
            // Plot raw sensor data and stationary periods (ScottPlot → PNG)
            // -------------------------------------------------------------------------
            {
                var plt = new ScottPlot.Plot();
                // Subplot 1: Gyroscope
                var gyrXSig = plt.Add.SignalXY(timeVec, gyrX); gyrXSig.LegendText = "X"; gyrXSig.Color = ScottPlot.Color.FromHex("#FF0000");
                var gyrYSig = plt.Add.SignalXY(timeVec, gyrY); gyrYSig.LegendText = "Y"; gyrYSig.Color = ScottPlot.Color.FromHex("#00FF00");
                var gyrZSig = plt.Add.SignalXY(timeVec, gyrZ); gyrZSig.LegendText = "Z"; gyrZSig.Color = ScottPlot.Color.FromHex("#0000FF");
                plt.Title("Gyroscope");
                plt.XLabel("Time (s)");
                plt.YLabel("Angular velocity (°/s)");
                plt.ShowLegend();
                plt.SavePng("sensor_gyro.png", 1000, 400);
            }
            {
                var plt = new ScottPlot.Plot();
                var aXSig = plt.Add.SignalXY(timeVec, accX); aXSig.LegendText = "X"; aXSig.Color = ScottPlot.Color.FromHex("#FF0000");
                var aYSig = plt.Add.SignalXY(timeVec, accY); aYSig.LegendText = "Y"; aYSig.Color = ScottPlot.Color.FromHex("#00FF00");
                var aZSig = plt.Add.SignalXY(timeVec, accZ); aZSig.LegendText = "Z"; aZSig.Color = ScottPlot.Color.FromHex("#0000FF");
                double[] filtLine = accMagFilt;
                double[] statLine = stationary.Select(s => s ? 1.0 : 0.0).ToArray();
                var fSig = plt.Add.SignalXY(timeVec, filtLine); fSig.LegendText = "Filtered"; fSig.Color = ScottPlot.Color.FromHex("#000000");
                var sSig = plt.Add.SignalXY(timeVec, statLine); sSig.LegendText = "Stationary"; sSig.Color = ScottPlot.Color.FromHex("#000000");
                plt.Title("Accelerometer");
                plt.XLabel("Time (s)");
                plt.YLabel("Acceleration (g)");
                plt.ShowLegend();
                plt.SavePng("sensor_acc.png", 1000, 400);
            }
            Console.WriteLine("Sensor plots saved: sensor_gyro.png, sensor_acc.png");

            // -------------------------------------------------------------------------
            // Compute orientation (Mahony AHRS)
            // -------------------------------------------------------------------------
            double[,] quat = new double[N, 4];
            var AHRSalgorithm = new AHRS(samplePeriod: samplePeriod, kp: 1.0, kpInit: 1.0);

            // Initial convergence — use first stationary samples (up to 10)
            int[] statIndices = Enumerable.Range(0, N).Where(i => stationary[i]).ToArray();
            int[] indexSelInit = statIndices.Length > 0
                ? statIndices.Take(Math.Min(10, statIndices.Length)).ToArray()
                : new[] { 0 };

            double meanAccX = indexSelInit.Select(i => accX[i]).Average();
            double meanAccY = indexSelInit.Select(i => accY[i]).Average();
            double meanAccZ = indexSelInit.Select(i => accZ[i]).Average();

            // 2000 iterations on mean stationary acceleration with zero gyro
            for (int i = 0; i < 2000; i++)
                AHRSalgorithm.UpdateIMU(new[] { 0.0, 0.0, 0.0 }, new[] { meanAccX, meanAccY, meanAccZ });

            // For all data
            for (int t = 0; t < N; t++)
            {
                AHRSalgorithm.Kp = stationary[t] ? 0.5 : 0.0;
                AHRSalgorithm.UpdateIMU(
                    new[] { gyrX[t] * Math.PI / 180.0, gyrY[t] * Math.PI / 180.0, gyrZ[t] * Math.PI / 180.0 },
                    new[] { accX[t], accY[t], accZ[t] });
                quat[t, 0] = AHRSalgorithm.Quaternion[0];
                quat[t, 1] = AHRSalgorithm.Quaternion[1];
                quat[t, 2] = AHRSalgorithm.Quaternion[2];
                quat[t, 3] = AHRSalgorithm.Quaternion[3];
            }

            // -------------------------------------------------------------------------
            // Compute translational accelerations
            // acc (body) → Earth frame:  acc = quaternRotate([accX,accY,accZ], quaternConj(quat))
            // -------------------------------------------------------------------------
            double[,] accBody = new double[N, 3];
            for (int i = 0; i < N; i++) { accBody[i, 0] = accX[i]; accBody[i, 1] = accY[i]; accBody[i, 2] = accZ[i]; }

            double[,] quatConj = QuaternConj.Conjugate(quat);
            double[,] acc = QuaternRotate.Rotate(accBody, quatConj);

            // acc = acc * 9.81  (convert to m/s/s)
            for (int i = 0; i < N; i++)
            { acc[i, 0] *= 9.81; acc[i, 1] *= 9.81; acc[i, 2] *= 9.81; }

            // Plot accelerations
            {
                double[] aX = Enumerable.Range(0,N).Select(i=>acc[i,0]).ToArray();
                double[] aY = Enumerable.Range(0,N).Select(i=>acc[i,1]).ToArray();
                double[] aZ = Enumerable.Range(0,N).Select(i=>acc[i,2]).ToArray();
                var plt = new ScottPlot.Plot();
                var s1 = plt.Add.SignalXY(timeVec, aX); s1.LegendText="X"; s1.Color=ScottPlot.Color.FromHex("#FF0000");
                var s2 = plt.Add.SignalXY(timeVec, aY); s2.LegendText="Y"; s2.Color=ScottPlot.Color.FromHex("#00FF00");
                var s3 = plt.Add.SignalXY(timeVec, aZ); s3.LegendText="Z"; s3.Color=ScottPlot.Color.FromHex("#0000FF");
                plt.Title("Acceleration"); plt.XLabel("Time (s)"); plt.YLabel("Acceleration (m/s/s)");
                plt.ShowLegend();
                plt.SavePng("accelerations.png", 1000, 300);
                Console.WriteLine("Plot saved: accelerations.png");
            }

            // -------------------------------------------------------------------------
            // Compute translational velocities
            // -------------------------------------------------------------------------
            // acc[:, 2] -= 9.81  (remove gravity from Z)
            for (int i = 0; i < N; i++) acc[i, 2] -= 9.81;

            // Integrate acceleration → velocity; reset to 0 when stationary
            double[,] vel = new double[N, 3];
            for (int t = 1; t < N; t++)
            {
                vel[t, 0] = vel[t-1, 0] + acc[t, 0] * samplePeriod;
                vel[t, 1] = vel[t-1, 1] + acc[t, 1] * samplePeriod;
                vel[t, 2] = vel[t-1, 2] + acc[t, 2] * samplePeriod;
                if (stationary[t])
                { vel[t, 0] = 0.0; vel[t, 1] = 0.0; vel[t, 2] = 0.0; }
            }

            // Compute integral drift during non-stationary periods
            double[,] velDrift = new double[N, 3];

            // diff(stationary) to find start/end of stationary periods
            int[] diffStat = new int[N];
            for (int i = 1; i < N; i++)
                diffStat[i] = (stationary[i] ? 1 : 0) - (stationary[i-1] ? 1 : 0);

            // stationaryStart = where prepended-0+diffStat == -1
            // stationaryEnd   = where prepended-0+diffStat == +1
            int[] diffStatFull = new int[N];
            diffStatFull[0] = 0;
            for (int i = 1; i < N; i++) diffStatFull[i] = diffStat[i];

            var stationaryStart = new System.Collections.Generic.List<int>();
            var stationaryEnd   = new System.Collections.Generic.List<int>();
            for (int i = 0; i < N; i++)
            {
                if (diffStatFull[i] == -1) stationaryStart.Add(i);
                if (diffStatFull[i] ==  1) stationaryEnd.Add(i);
            }

            // Edge case: if signal starts/ends in motion
            if (!stationary[0]) stationaryStart.Insert(0, 0);
            if (!stationary[N-1]) stationaryEnd.Add(N);

            for (int i = 0; i < stationaryEnd.Count; i++)
            {
                int si = i < stationaryStart.Count ? stationaryStart[i] : 0;
                int ei = stationaryEnd[i];
                if (ei > N) ei = N;
                int segLen = ei - si;
                if (segLen <= 0) continue;

                double driftRateX = vel[ei-1, 0] / segLen;
                double driftRateY = vel[ei-1, 1] / segLen;
                double driftRateZ = vel[ei-1, 2] / segLen;

                for (int k = 0; k < segLen; k++)
                {
                    velDrift[si + k, 0] = (k + 1) * driftRateX;
                    velDrift[si + k, 1] = (k + 1) * driftRateY;
                    velDrift[si + k, 2] = (k + 1) * driftRateZ;
                }
            }

            // Remove drift
            for (int i = 0; i < N; i++)
            { vel[i, 0] -= velDrift[i, 0]; vel[i, 1] -= velDrift[i, 1]; vel[i, 2] -= velDrift[i, 2]; }

            // Plot velocity
            {
                double[] vX = Enumerable.Range(0,N).Select(i=>vel[i,0]).ToArray();
                double[] vY = Enumerable.Range(0,N).Select(i=>vel[i,1]).ToArray();
                double[] vZ = Enumerable.Range(0,N).Select(i=>vel[i,2]).ToArray();
                var plt = new ScottPlot.Plot();
                var s1 = plt.Add.SignalXY(timeVec, vX); s1.LegendText="X"; s1.Color=ScottPlot.Color.FromHex("#FF0000");
                var s2 = plt.Add.SignalXY(timeVec, vY); s2.LegendText="Y"; s2.Color=ScottPlot.Color.FromHex("#00FF00");
                var s3 = plt.Add.SignalXY(timeVec, vZ); s3.LegendText="Z"; s3.Color=ScottPlot.Color.FromHex("#0000FF");
                plt.Title("Velocity"); plt.XLabel("Time (s)"); plt.YLabel("Velocity (m/s)");
                plt.ShowLegend();
                plt.SavePng("velocity.png", 1000, 300);
                Console.WriteLine("Plot saved: velocity.png");
            }

            // -------------------------------------------------------------------------
            // Compute translational position
            // -------------------------------------------------------------------------
            double[,] pos = new double[N, 3];
            for (int t = 1; t < N; t++)
            {
                pos[t, 0] = pos[t-1, 0] + vel[t, 0] * samplePeriod;
                pos[t, 1] = pos[t-1, 1] + vel[t, 1] * samplePeriod;
                pos[t, 2] = pos[t-1, 2] + vel[t, 2] * samplePeriod;
            }

            // --- Continuous Z-drift correction: flatten Z per step (Script.py lines 292-313) ---
            for (int i = 0; i < stationaryEnd.Count; i++)
            {
                int si = i < stationaryStart.Count ? stationaryStart[i] : 0;
                int ei = stationaryEnd[i]; if (ei > N) ei = N;
                int segLen = ei - si; if (segLen <= 0) continue;

                double deltaZ = pos[ei-1, 2] - pos[si, 2];
                double[] driftRamp = new double[segLen];
                for (int k = 0; k < segLen; k++)
                    driftRamp[k] = si == ei-1 ? deltaZ : deltaZ * k / (segLen - 1.0);

                for (int k = 0; k < segLen; k++)
                    pos[si + k, 2] -= driftRamp[k];

                if (ei < N)
                    for (int k = ei; k < N; k++)
                        pos[k, 2] -= deltaZ;
            }

            // Translate so min Z == 0
            double minZ = Enumerable.Range(0, N).Min(i => pos[i, 2]);
            for (int i = 0; i < N; i++) pos[i, 2] -= minZ;

            // Plot position
            {
                double[] pX = Enumerable.Range(0,N).Select(i=>pos[i,0]).ToArray();
                double[] pY = Enumerable.Range(0,N).Select(i=>pos[i,1]).ToArray();
                double[] pZ = Enumerable.Range(0,N).Select(i=>pos[i,2]).ToArray();
                var plt = new ScottPlot.Plot();
                var s1 = plt.Add.SignalXY(timeVec, pX); s1.LegendText="X"; s1.Color=ScottPlot.Color.FromHex("#FF0000");
                var s2 = plt.Add.SignalXY(timeVec, pY); s2.LegendText="Y"; s2.Color=ScottPlot.Color.FromHex("#00FF00");
                var s3 = plt.Add.SignalXY(timeVec, pZ); s3.LegendText="Z"; s3.Color=ScottPlot.Color.FromHex("#0000FF");
                plt.Title("Position"); plt.XLabel("Time (s)"); plt.YLabel("Position (m)");
                plt.ShowLegend();
                plt.SavePng("position.png", 1000, 400);
                Console.WriteLine("Plot saved: position.png");
            }

            // -------------------------------------------------------------------------
            // 3D animation — 6DOF SixDofAnimation port
            // -------------------------------------------------------------------------
            double fs = double.Parse(freqStr, CultureInfo.InvariantCulture);
            double samplePlotFreq = 2;
            double spinDeg = 120.0;

            // posPlot / quatPlot: append extraTime=20s of last value
            int extraSamples = (int)(20.0 * (1.0 / samplePeriod));
            double[,] posPlot  = new double[N + extraSamples, 3];
            double[,] quatPlot = new double[N + extraSamples, 4];
            for (int i = 0; i < N; i++)
            { posPlot[i,0]=pos[i,0]; posPlot[i,1]=pos[i,1]; posPlot[i,2]=pos[i,2];
              quatPlot[i,0]=quat[i,0]; quatPlot[i,1]=quat[i,1]; quatPlot[i,2]=quat[i,2]; quatPlot[i,3]=quat[i,3]; }
            for (int i = N; i < N + extraSamples; i++)
            { posPlot[i,0]=pos[N-1,0]; posPlot[i,1]=pos[N-1,1]; posPlot[i,2]=pos[N-1,2];
              quatPlot[i,0]=quat[N-1,0]; quatPlot[i,1]=quat[N-1,1]; quatPlot[i,2]=quat[N-1,2]; quatPlot[i,3]=quat[N-1,3]; }

            int totalFrames = posPlot.GetLength(0);
            int plotStep = (int)samplePlotFreq;

            // Build rotation matrices from quaternion
            double[,,] R = Quatern2RotMat.ConvertToFlat3D(quatPlot);

            // spin_array = np.arange(100, 100+Spin + Spin/(len(posPlot)-1), Spin/(len(posPlot)-1))
            double spinStep = spinDeg / (totalFrames - 1);
            double[] spinArray = new double[totalFrames];
            for (int i = 0; i < totalFrames; i++)
                spinArray[i] = 100.0 + i * spinStep;

            SixDofAnimation.Run(posPlot, R, fs, plotStep, spinArray);
        }
    }
}
