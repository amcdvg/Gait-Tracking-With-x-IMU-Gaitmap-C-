using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using GaitTracking.Core.Ahrs;
using GaitTracking.Core.Quaternions;
using GaitTracking.Core.Signal;
using GaitTracking.UI.Plots;
using GaitTracking.UI.Animation;

namespace GaitTracking.App
{
    public static class ScriptTwoSensors
    {
        public static void Run(string filePath, bool noAnimation = false)
        {
            double startTime = 0, stopTime = 10000;

            // -------------------------------------------------------------------------
            // Read header: Frecuencia
            // -------------------------------------------------------------------------
            double samplePeriod = 1.0 / 50.0;
            string freqStr = "50";
            try
            {
                string first = File.ReadLines(filePath).First().Trim();
                if (first.Contains("Frecuencia"))
                {
                    freqStr = first.Split(';')[1].Replace(",", ".");
                    Console.WriteLine($"Frecuencia detectada: {freqStr} Hz");
                    samplePeriod = 1.0 / double.Parse(freqStr, CultureInfo.InvariantCulture);
                }
            }
            catch (Exception e) { Console.WriteLine($"Warning: {e.Message}"); }

            double fsVal = 1.0 / samplePeriod;

            // -------------------------------------------------------------------------
            // Read CSV — find canal names (canales repetidos)
            // -------------------------------------------------------------------------
            var allLines = File.ReadAllLines(filePath);
            var headers = allLines[1].Split(';');
            int iCanal = Array.IndexOf(headers, "canal");
            int iId    = Array.IndexOf(headers, "id");

            var dataRows = allLines.Skip(2)
                .Select(l => l.Split(';'))
                .Where(p => p.Length > Math.Max(iCanal, iId))
                .ToList();

            // Python line 44: canales = sorted(canales_repetidos)
            // Python line 51: df[(canal == canales[0]) & id==1]  → canal1 = canales[0]
            // Python line 51: df[(canal == canales[-1]) & id==1] → canal2_tl = canales[-1] (top-level)
            // Python line 399/596: load_imu_data(filePath, canales[1]) → canal2_gm = canales[1] (gaitmap)
            var canales = dataRows
                .GroupBy(r => r[iCanal].Trim())
                .Where(g => g.Count() > 1)
                .Select(g => g.Key)
                .OrderBy(k => k)
                .ToList();

            if (canales.Count < 2)
            {
                Console.WriteLine("No se encontraron 2 canales duplicados.");
                return;
            }
            string canal1    = canales[0];         // canales[0]  — always first
            string canal2    = canales[canales.Count - 1]; // canales[-1] — top-level load
            string canal2Gm  = canales[1];         // canales[1]  — gaitmap load (same as [-1] for 2-channel, Mov2 for 3-channel)
            Console.WriteLine($"Canales: {canal1}, {canal2}");

            // -------------------------------------------------------------------------
            // Load top-level data — mirrors Python lines 64-107
            // RAW gyro (no bias), acc units per Python (sum for id2, /9.81 for 50Hz no-id2)
            // Used for: plots, stationary, AHRS path
            // -------------------------------------------------------------------------
            var (accX1, accY1, accZ1, gyrX1, gyrY1, gyrZ1, hasId2) =
                ScriptTwoSensorsDataLoader.LoadTopLevelData(filePath, canal1, fsVal);
            var (accX2, accY2, accZ2, gyrX2, gyrY2, gyrZ2, _) =
                ScriptTwoSensorsDataLoader.LoadTopLevelData(filePath, canal2, fsVal);

            // -------------------------------------------------------------------------
            // Frame: indexSel where time >= startTime && <= stopTime
            // -------------------------------------------------------------------------
            int maxN = Math.Min(accX1.Length, accX2.Length);
            double[] timeVec = Enumerable.Range(0, maxN).Select(i => i * samplePeriod).ToArray();

            var sel = Enumerable.Range(0, maxN)
                .Where(i => timeVec[i] >= startTime && timeVec[i] <= stopTime)
                .ToArray();

            timeVec = sel.Select(i => timeVec[i]).ToArray();
            accX1 = sel.Select(i => accX1[i]).ToArray(); accY1 = sel.Select(i => accY1[i]).ToArray(); accZ1 = sel.Select(i => accZ1[i]).ToArray();
            gyrX1 = sel.Select(i => gyrX1[i]).ToArray(); gyrY1 = sel.Select(i => gyrY1[i]).ToArray(); gyrZ1 = sel.Select(i => gyrZ1[i]).ToArray();
            accX2 = sel.Select(i => accX2[i]).ToArray(); accY2 = sel.Select(i => accY2[i]).ToArray(); accZ2 = sel.Select(i => accZ2[i]).ToArray();
            gyrX2 = sel.Select(i => gyrX2[i]).ToArray(); gyrY2 = sel.Select(i => gyrY2[i]).ToArray(); gyrZ2 = sel.Select(i => gyrZ2[i]).ToArray();
            int N = timeVec.Length;

            // -------------------------------------------------------------------------
            // Stationary detection (both sensors)
            // -------------------------------------------------------------------------
            bool[] stat1 = ScriptTwoSensorsDataLoader.DetectStationary(accX1, accY1, accZ1, samplePeriod);
            bool[] stat2 = ScriptTwoSensorsDataLoader.DetectStationary(accX2, accY2, accZ2, samplePeriod);

            // accMagFilt computed later (with all other plots) to preserve Python order

            // -------------------------------------------------------------------------
            // Activity classifier
            // -------------------------------------------------------------------------
            double[] accMag1 = Enumerable.Range(0, N).Select(i =>
                Math.Sqrt(accX1[i]*accX1[i] + accY1[i]*accY1[i] + accZ1[i]*accZ1[i])).ToArray();
            string actividad = ScriptTwoSensorsDataLoader.ClassifyActivity(accMag1, freqStr);
            Console.WriteLine($"\n--- ACTIVIDAD: {actividad.ToUpper()} ---\n");

            // =========================================================================
            // Trajectory — conditional: gaitmap pipeline vs AHRS manual
            // Mirrors Python ScriptTwoSensors.py lines 424-624.
            // =========================================================================
            double[,] pos1, pos2, vel1, vel2, acc1, acc2;
            double[,] quat1, quat2;
            double cosA = 1, sinA = 0, angle1 = 0;

            bool useGaitmap = actividad == "correr" || actividad == "salto" || freqStr == "100";

            if (useGaitmap)
            {
                Console.WriteLine("-> Usando pipeline Gaitmap (PcaAlignment + RtsKalman)");

                // Re-load with bias-corrected gyro for Gaitmap — mirrors Python load_imu_data()
                var (ap1,am1,as1,gp1,gm1,gs1) = ScriptTwoSensorsDataLoader.LoadImuData(filePath, canal1, fsVal);
                // Python gaitmap path always uses canales[1] (lines 399, 596, 786)
                var (ap2,am2,as2,gp2,gm2,gs2) = ScriptTwoSensorsDataLoader.LoadImuData(filePath, canal2Gm, fsVal);
                int ng = Math.Min(Math.Min(ap1.Length, ap2.Length), N);
                double[,] imuRaw1 = BuildImu6(ap1,am1,as1,gp1,gm1,gs1,ng);
                double[,] imuRaw2 = BuildImu6(ap2,am2,as2,gp2,gm2,gs2,ng);

                // PcaAlignment — target_axis="y", pca_plane=("gyr_x","gyr_y")
                double[,] aligned1 = GaitmapPipeline.ApplyPcaAlignment(imuRaw1);
                double[,] aligned2 = GaitmapPipeline.ApplyPcaAlignment(imuRaw2);

                // Python correr@50Hz (line 394): umbral=20.0
                // Python correr@100Hz (line 626 block): umbral NOT changed (34.0 default)
                // Python salto (line 591): umbral NOT changed (34.0 default)
                double umbral = (actividad == "correr" && freqStr != "100") ? 20.0 : 34.0;
                var (pos1Gm, q1Gm) = GaitmapPipeline.ProcessTrajectory(aligned1, fsVal, actividad, umbral, freqStr);
                var (pos2Gm, q2Gm) = GaitmapPipeline.ProcessTrajectory(aligned2, fsVal, actividad, umbral, freqStr);

                int minLen = Math.Min(Math.Min(pos1Gm.GetLength(0), pos2Gm.GetLength(0)), N);
                pos1  = Slice2D(pos1Gm, minLen);  pos2  = Slice2D(pos2Gm,  minLen);
                quat1 = Slice2D(q1Gm,   minLen);  quat2 = Slice2D(q2Gm,   minLen);
                N = minLen;
                timeVec = timeVec.Take(N).ToArray();

                // vel/acc: Python np.vstack([0,0,0], np.diff(pos, axis=0)*fs)
                // First row = [0,0,0], rest = forward differences * fs
                vel1 = DiffVstack(pos1, N, fsVal);
                vel2 = DiffVstack(pos2, N, fsVal);
                acc1 = DiffVstack(vel1, N, fsVal);
                acc2 = DiffVstack(vel2, N, fsVal);

                // Z floor + translate to start at 0 (mirrors Python lines 620-624 / 808-812)
                double z0_1 = pos1[0,2], z0_2 = pos2[0,2];
                for(int i=0;i<N;i++){ pos1[i,2]=Math.Max(0,pos1[i,2]-z0_1); pos2[i,2]=Math.Max(0,pos2[i,2]-z0_2); }

                // For 'correr': scale S1 Z so percentile98(S1_z) == percentile98(S2_z) (Python lines 432-435)
                if (actividad == "correr")
                {
                    double pz1 = Percentile(Enumerable.Range(0,N).Select(i=>pos1[i,2]).ToArray(), 98);
                    double pz2 = Percentile(Enumerable.Range(0,N).Select(i=>pos2[i,2]).ToArray(), 98);
                    if (pz1 > 0.001 && pz2 > 0.001)
                        for(int i=0;i<N;i++) pos1[i,2] *= pz2/pz1;
                }

                // Diagnostics — compare with Python output BEFORE post-processing
                Console.WriteLine($"[DIAG PRE] N={N}  pos1[N-1]=({pos1[N-1,0]:F4},{pos1[N-1,1]:F4},{pos1[N-1,2]:F4})");
                double maxZ1p=Enumerable.Range(0,N).Max(i=>pos1[i,2]);
                Console.WriteLine($"[DIAG PRE] maxZ1={maxZ1p:F4}  maxAbsVelX1={Enumerable.Range(0,N).Max(i=>Math.Abs(vel1[i,0])):F4}");
            }
            else
            {
                Console.WriteLine("-> Usando pipeline AHRS manual (Mahony)");

                ComputeAhrsTrajectory(
                    accX1,accY1,accZ1,gyrX1,gyrY1,gyrZ1,stat1,
                    samplePeriod,N,out pos1,out vel1,out acc1,out quat1);
                ComputeAhrsTrajectory(
                    accX2,accY2,accZ2,gyrX2,gyrY2,gyrZ2,stat2,
                    samplePeriod,N,out pos2,out vel2,out acc2,out quat2);

                double mz1=Enumerable.Range(0,N).Min(i=>pos1[i,2]);
                double mz2=Enumerable.Range(0,N).Min(i=>pos2[i,2])+0.065;
                for(int i=0;i<N;i++){pos1[i,2]=Math.Max(0,pos1[i,2]-mz1);pos2[i,2]=Math.Max(0,pos2[i,2]-mz2);}
            }

            // =========================================================================
            // POST-PROCESSING (activity-specific)
            // =========================================================================
            if (actividad == "salto")
            {
                // Enforce +X/+Y
                if(pos1[N-1,0]-pos1[0,0]<0){for(int i=0;i<N;i++){pos1[i,0]=-pos1[i,0];}}
                if(pos1[N-1,1]-pos1[0,1]<0){for(int i=0;i<N;i++){pos1[i,1]=-pos1[i,1];}}
                if(pos2[N-1,0]-pos2[0,0]<0){for(int i=0;i<N;i++){pos2[i,0]=-pos2[i,0];}}
                if(pos2[N-1,1]-pos2[0,1]<0){for(int i=0;i<N;i++){pos2[i,1]=-pos2[i,1];}}

                const double anchoPelvico = 0.05;
                double dist2 = Math.Sqrt(Math.Pow(pos1[N-1,0]-pos1[0,0],2)+Math.Pow(pos1[N-1,1]-pos1[0,1],2));
                double vecIzqX, vecIzqY;
                if (dist2 > 0.1)
                {
                    angle1 = ScriptTwoSensorsDataLoader.CalcYawPca(pos1);
                    double yaw2 = ScriptTwoSensorsDataLoader.CalcYawPca(pos2);
                    double dYaw = angle1 - yaw2;
                    cosA = Math.Cos(dYaw); sinA = Math.Sin(dYaw);
                    for(int i=0;i<N;i++)
                    { double xr=pos2[i,0]*cosA-pos2[i,1]*sinA,yr=pos2[i,0]*sinA+pos2[i,1]*cosA; pos2[i,0]=xr;pos2[i,1]=yr; }
                    vecIzqX = -Math.Sin(angle1)*anchoPelvico;
                    vecIzqY =  Math.Cos(angle1)*anchoPelvico;
                }
                else
                { cosA=1;sinA=0; vecIzqX=0;vecIzqY=anchoPelvico; }
                for(int i=0;i<N;i++){pos2[i,0]+=vecIzqX;pos2[i,1]+=vecIzqY;}
                for(int i=0;i<N;i++){pos1[i,2]=Math.Max(0,pos1[i,2]);pos2[i,2]=Math.Max(0,pos2[i,2]);}
            }
            else
            {
                // Marcha / Correr — mirrors Python lines 1159-1291
                double dist2 = Math.Sqrt(Math.Pow(pos1[N-1,0]-pos1[0,0],2)+Math.Pow(pos1[N-1,1]-pos1[0,1],2));
                if (dist2 > 0.1)
                {
                    angle1 = ScriptTwoSensorsDataLoader.CalcYawPca(pos1);
                    double angle2 = ScriptTwoSensorsDataLoader.CalcYawPca(pos2);
                    double dYaw = angle1 - angle2;
                    cosA = Math.Cos(dYaw); sinA = Math.Sin(dYaw);

                    // Rotate pos2 around its centroid (Python lines 1183-1193)
                    double cx2=Enumerable.Range(0,N).Average(i=>pos2[i,0]);
                    double cy2=Enumerable.Range(0,N).Average(i=>pos2[i,1]);
                    for(int i=0;i<N;i++){pos2[i,0]-=cx2;pos2[i,1]-=cy2;}
                    for(int i=0;i<N;i++){double xr=pos2[i,0]*cosA-pos2[i,1]*sinA,yr=pos2[i,0]*sinA+pos2[i,1]*cosA;pos2[i,0]=xr+cx2;pos2[i,1]=yr+cy2;}

                    // Rotate vel2 and acc2 with same angle (Python lines 1195-1203)
                    for(int i=0;i<N;i++){double xr=vel2[i,0]*cosA-vel2[i,1]*sinA,yr=vel2[i,0]*sinA+vel2[i,1]*cosA;vel2[i,0]=xr;vel2[i,1]=yr;}
                    for(int i=0;i<N;i++){double xr=acc2[i,0]*cosA-acc2[i,1]*sinA,yr=acc2[i,0]*sinA+acc2[i,1]*cosA;acc2[i,0]=xr;acc2[i,1]=yr;}

                    double[] dirFwd={Math.Cos(angle1),Math.Sin(angle1)};
                    double[] dirLat={-Math.Sin(angle1),Math.Cos(angle1)};
                    ApplyBellyDetrend(pos1,dirFwd,dirLat,N);
                    ApplyBellyDetrendSensor2(pos1,pos2,dirFwd,dirLat,N,0.0,0.10);
                }
                else
                {
                    for(int i=0;i<N;i++){pos2[i,0]=pos2[i,0]-pos2[0,0]+pos1[0,0];pos2[i,1]=pos2[i,1]-pos2[0,1]+pos1[0,1]+0.10;}
                }

                // Enforce +X/+Y — also negate vel/acc (Python lines 1270-1278)
                if(pos1[N-1,0]-pos1[0,0]<0)
                {
                    for(int i=0;i<N;i++){pos1[i,0]=-pos1[i,0];pos2[i,0]=-pos2[i,0];}
                    for(int i=0;i<N;i++){vel1[i,0]=-vel1[i,0];vel2[i,0]=-vel2[i,0];}
                    for(int i=0;i<N;i++){acc1[i,0]=-acc1[i,0];acc2[i,0]=-acc2[i,0];}
                }
                if(pos1[N-1,1]-pos1[0,1]<0)
                {
                    for(int i=0;i<N;i++){pos1[i,1]=-pos1[i,1];pos2[i,1]=-pos2[i,1];}
                    for(int i=0;i<N;i++){vel1[i,1]=-vel1[i,1];vel2[i,1]=-vel2[i,1];}
                    for(int i=0;i<N;i++){acc1[i,1]=-acc1[i,1];acc2[i,1]=-acc2[i,1];}
                }

                // Both sensors start at X=0 (Python lines 1283-1284)
                double ox1=pos1[0,0], ox2=pos2[0,0];
                for(int i=0;i<N;i++){pos1[i,0]-=ox1;pos2[i,0]-=ox2;}
                for(int i=0;i<N;i++){pos1[i,2]=Math.Max(0,pos1[i,2]);pos2[i,2]=Math.Max(0,pos2[i,2]);}

                // Python natural result: S1_Y > S2_Y always (never cross)
                // minGapY = min(pos1[i,1] - pos2[i,1]); negative means S2 is above S1 somewhere
                // Fix: shift S2 DOWN (subtract) by (0.02 - minGapY) to ensure 2cm gap
                double minGapY = Enumerable.Range(0,N).Min(i=>pos1[i,1]-pos2[i,1]);
                if (minGapY < 0.02)
                {
                    double shift = 0.02 - minGapY; // positive = shift S2 down in Y
                    for(int i=0;i<N;i++) pos2[i,1] -= shift;
                }
            }

            // POST-processing diagnostics (Python reference: salto pos1[-1]=(5.7934,0.0035,0), pos2[-1]=(6.8529,-0.1435,0))
            Console.WriteLine($"[DIAG POST] pos1[N-1]=({pos1[N-1,0]:F4},{pos1[N-1,1]:F4},{pos1[N-1,2]:F4})");
            Console.WriteLine($"[DIAG POST] pos2[N-1]=({pos2[N-1,0]:F4},{pos2[N-1,1]:F4},{pos2[N-1,2]:F4})");
            Console.WriteLine($"[DIAG POST] maxX1={Enumerable.Range(0,N).Max(i=>pos1[i,0]):F4}  maxY1={Enumerable.Range(0,N).Max(i=>pos1[i,1]):F4}");

            // XZ comparison every 100 samples (Python ref @ salto):
            // [0]   s1=(0.000,0.000) s2=(0.001,0.000)
            // [100] s1=(-0.002,0.000) s2=(0.006,0.000)
            // [200] s1=(0.306,0.006) s2=(0.672,0.021)
            // [300] s1=(1.400,0.016) s2=(1.329,0.000)
            // [400] s1=(1.907,0.000) s2=(2.604,0.036)
            // [500] s1=(2.720,0.000) s2=(3.528,0.000)
            // [600] s1=(3.801,0.000) s2=(4.625,0.022)
            // [700] s1=(4.648,0.000) s2=(6.141,0.018)
            // [800] s1=(5.735,0.048) s2=(6.849,0.015)
            Console.WriteLine("[XZ DIAG] Every 100 samples:");
            for(int di=0;di<N;di+=100)
                Console.WriteLine($"  [{di}] s1=({pos1[di,0]:F3},{pos1[di,2]:F3}) s2=({pos2[di,0]:F3},{pos2[di,2]:F3})");

            // =========================================================================
            // 2D Plots — Raylib interactive windows (mirrors Python matplotlib exactly)
            // =========================================================================
            if (!noAnimation)
            {
                // fig_sensor1 / fig_sensor2 — 2 subplots: Gyro + Acc+filtered+stationary
                double[] accMagFilt1 = ScriptTwoSensorsDataLoader.ComputeAccMagFilt(accX1, accY1, accZ1, samplePeriod);
                double[] accMagFilt2 = ScriptTwoSensorsDataLoader.ComputeAccMagFilt(accX2, accY2, accZ2, samplePeriod);
                RaylibPlotViewer.ShowSensorData(timeVec, gyrX1,gyrY1,gyrZ1, accX1,accY1,accZ1,
                    accMagFilt1, stat1, $"Sensor 1 ({canal1})");
                RaylibPlotViewer.ShowSensorData(timeVec, gyrX2,gyrY2,gyrZ2, accX2,accY2,accZ2,
                    accMagFilt2, stat2, $"Sensor 2 ({canal2})");

                // Peak analysis
                double pct99 = ScriptTwoSensorsDataLoader.Percentile99(accMag1);
                double varE  = ScriptTwoSensorsDataLoader.ComputeVariance(accMag1);
                RaylibPlotViewer.ShowPeakAnalysis(timeVec, accMag1, pct99, varE, actividad);

                // fig_acc — Accelerations (S1 top, S2 bottom)
                RaylibPlotViewer.ShowAccVelPos(timeVec, acc1, acc2, N,
                    canal1, canal2, "Acceleration", "Acceleration (m/s/s)");

                // fig_vel — Velocity
                RaylibPlotViewer.ShowAccVelPos(timeVec, vel1, vel2, N,
                    canal1, canal2, "Velocity", "Velocity (m/s)");

                // fig_pos — Position
                RaylibPlotViewer.ShowPosition(timeVec, pos1, pos2, N, canal1, canal2);

                // fig_comp — Position Comparison (XY top + Z-time bottom)
                RaylibPlotViewer.ShowComparison(pos1, pos2, timeVec, N, canal1, canal2);

                // fig_yz — Y vs Z View
                RaylibPlotViewer.ShowYZView(pos1, pos2, N, canal1, canal2);

                // fig_xz — X vs Z View
                RaylibPlotViewer.ShowXZView(pos1, pos2, N, canal1, canal2);
            }
            // 3D Animation (skip if --no-animation)
            // =========================================================================
            if (!noAnimation)
            {
                int extraSamples = (int)(20.0 * fsVal);
                var pp1 = AppendLast(pos1, N, extraSamples);
                var qq1 = AppendLast(quat1, N, extraSamples);
                var pp2 = AppendLast(pos2, N, extraSamples);
                var qq2 = AppendLast(quat2, N, extraSamples);

                int totalFrames = pp1.GetLength(0);

                double[,,] R1 = Quatern2RotMat.ConvertToFlat3D(qq1);
                double[,,] R2 = Quatern2RotMat.ConvertToFlat3D(qq2);

                // Apply per-activity R2 transformation — mirrors Python exactly:
                //   salto  L1147: R_mats_2[:,:,i] = R_align.dot(R_mats_2[:,:,i])
                //          where R_align = [[cosA,-sinA,0],[sinA,cosA,0],[0,0,1]]
                //   correr L1437: R_mats_2[:,:,i] = quatern2rotMat(quatPlot2)[..., 0]  (freeze frame 0)
                if (actividad == "salto")
                {
                    // Apply yaw R_align (PCA-computed cosA/sinA) to every frame of R2
                    int nf = R2.GetLength(2);
                    for (int i = 0; i < nf; i++)
                    {
                        // R_align @ R2[:,:,i]  (only top-left 2×2 rows are affected by yaw)
                        for (int col = 0; col < 3; col++)
                        {
                            double r0 = R2[0, col, i], r1 = R2[1, col, i];
                            R2[0, col, i] = cosA * r0 - sinA * r1;
                            R2[1, col, i] = sinA * r0 + cosA * r1;
                        }
                    }
                }
                else
                {
                    // correr / marcha: freeze R2 to frame 0 (Python L1437-1438)
                    int nf = R2.GetLength(2);
                    for (int i = 1; i < nf; i++)
                        for (int r = 0; r < 3; r++)
                            for (int c = 0; c < 3; c++)
                                R2[r, c, i] = R2[r, c, 0];
                }

                // Python L1429: spin_array = np.arange(100, 100+120+120/(len-1), 120/(len-1))
                double spinStep2 = 120.0 / Math.Max(1, totalFrames - 1);
                var spinList = new List<double>();
                for (double v = 100.0; v <= 100.0 + 120.0 + spinStep2 + 1e-9; v += spinStep2)
                    spinList.Add(v);
                while (spinList.Count > totalFrames) spinList.RemoveAt(spinList.Count - 1);
                while (spinList.Count < totalFrames) spinList.Add(spinList[spinList.Count - 1]);
                double[] spinArray2 = spinList.ToArray();

                // freezeR2=false because we already applied the correct R2 transformation above
                SixDofAnimationTwoSensors.Run(pp1, R1, pp2, R2, fsVal,
                    samplePlotFreq: 2, spinArray: spinArray2,
                    trail: "All", axisLength: 0.009,
                    xlabel: "X (m)", ylabel: "Y (m)", zlabel: "Z (m)",
                    showLegend: true,
                    freezeR2: false);  // R2 already transformed above
            }
            else
            {
                Console.WriteLine("3D animation skipped (--no-animation).");
            }
        }

        // =========================================================================
        // AHRS trajectory — mirrors the manual (50Hz) path in ScriptTwoSensors.py
        // =========================================================================
        static void ComputeAhrsTrajectory(
            double[] accX, double[] accY, double[] accZ,
            double[] gyrX, double[] gyrY, double[] gyrZ,
            bool[] stat, double samplePeriod, int N,
            out double[,] pos, out double[,] vel, out double[,] acc,
            out double[,] quat)
        {
            quat = new double[N, 4];
            var ahrs = new AHRS(samplePeriod: samplePeriod, kp: 1.0, kpInit: 1.0);

            // Initial convergence
            var statIdx = Enumerable.Range(0, N).Where(i => stat[i]).Take(10).DefaultIfEmpty(0).ToArray();
            double mAx = statIdx.Select(i => accX[i]).Average();
            double mAy = statIdx.Select(i => accY[i]).Average();
            double mAz = statIdx.Select(i => accZ[i]).Average();
            for (int i = 0; i < 2000; i++)
                ahrs.UpdateIMU(new[]{0.0,0.0,0.0}, new[]{mAx,mAy,mAz});

            for (int t = 0; t < N; t++)
            {
                ahrs.Kp = stat[t] ? 0.5 : 0.0;
                ahrs.UpdateIMU(
                    new[]{ gyrX[t]*Math.PI/180, gyrY[t]*Math.PI/180, gyrZ[t]*Math.PI/180 },
                    new[]{ accX[t], accY[t], accZ[t] });
                quat[t,0]=ahrs.Quaternion[0]; quat[t,1]=ahrs.Quaternion[1];
                quat[t,2]=ahrs.Quaternion[2]; quat[t,3]=ahrs.Quaternion[3];
            }

            // Earth-frame acceleration
            double[,] body = new double[N,3];
            for (int i=0;i<N;i++){body[i,0]=accX[i];body[i,1]=accY[i];body[i,2]=accZ[i];}
            acc = QuaternRotate.Rotate(body, QuaternConj.Conjugate(quat));
            for (int i=0;i<N;i++){acc[i,0]*=9.81;acc[i,1]*=9.81;acc[i,2]*=9.81;}
            for (int i=0;i<N;i++) acc[i,2]-=9.81;

            // Velocity integration with ZUPT
            vel = new double[N,3];
            for (int t=1;t<N;t++)
            {
                vel[t,0]=vel[t-1,0]+acc[t,0]*samplePeriod;
                vel[t,1]=vel[t-1,1]+acc[t,1]*samplePeriod;
                vel[t,2]=vel[t-1,2]+acc[t,2]*samplePeriod;
                if (stat[t]){vel[t,0]=0;vel[t,1]=0;vel[t,2]=0;}
            }

            // Drift removal
            var (starts, ends) = ScriptTwoSensorsDataLoader.GetStationaryBounds(stat);
            vel = ScriptTwoSensorsDataLoader.RemoveDriftVelocity(vel, stat);

            // Position integration
            pos = new double[N,3];
            for (int t=1;t<N;t++)
            {
                pos[t,0]=pos[t-1,0]+vel[t,0]*samplePeriod;
                pos[t,1]=pos[t-1,1]+vel[t,1]*samplePeriod;
                pos[t,2]=pos[t-1,2]+vel[t,2]*samplePeriod;
            }

            // Z drift correction
            ScriptTwoSensorsDataLoader.CorrectZDrift(pos, starts, ends);
        }

        // Belly detrend for sensor 1 (in-place)
        static void ApplyBellyDetrend(double[,] pos, double[] fwd, double[] lat, int N)
        {
            double[] rel_x = new double[N], rel_y = new double[N];
            for (int i=0;i<N;i++){rel_x[i]=pos[i,0]-pos[0,0]; rel_y[i]=pos[i,1]-pos[0,1];}
            double[] uX = new double[N], uY = new double[N];
            for (int i=0;i<N;i++){uX[i]=rel_x[i]*fwd[0]+rel_y[i]*fwd[1]; uY[i]=rel_x[i]*lat[0]+rel_y[i]*lat[1];}
            double span = uX[N-1]-uX[0]+1e-9;
            double[] xn = uX.Select(x=>(x-uX[0])/span).ToArray();
            double[] uYd = ScriptTwoSensorsDataLoader.PolyDetrend(xn, uY, 3);
            double ox=pos[0,0], oy=pos[0,1];
            for (int i=0;i<N;i++){pos[i,0]=ox+uX[i]*fwd[0]+uYd[i]*lat[0]; pos[i,1]=oy+uX[i]*fwd[1]+uYd[i]*lat[1];}
        }

        // Belly detrend for sensor 2 — exact Python L1233-1259
        static void ApplyBellyDetrendSensor2(double[,] pos1, double[,] pos2, double[] fwd, double[] lat, int N, double offX, double offY)
        {
            double[] rel_x=new double[N], rel_y=new double[N];
            for (int i=0;i<N;i++){rel_x[i]=pos2[i,0]-pos2[0,0]; rel_y[i]=pos2[i,1]-pos2[0,1];}
            double[] uX=new double[N], uY=new double[N];
            for (int i=0;i<N;i++){uX[i]=rel_x[i]*fwd[0]+rel_y[i]*fwd[1]; uY[i]=rel_x[i]*lat[0]+rel_y[i]*lat[1];}
            double span=uX[N-1]-uX[0]+1e-9;
            double[] xn=uX.Select(x=>(x-uX[0])/span).ToArray();
            double[] uYd=ScriptTwoSensorsDataLoader.PolyDetrend(xn, uY, 3);
            for (int i=0;i<N;i++)
            {
                pos2[i,0]=pos1[0,0]+((uX[i]+offX)*fwd[0]+(uYd[i]+offY)*lat[0]);
                pos2[i,1]=pos1[0,1]+((uX[i]+offX)*fwd[1]+(uYd[i]+offY)*lat[1]);
            }
        }

        // Append last frame (extra time)
        static double[,] AppendLast(double[,] arr, int N, int extra)
        {
            int cols = arr.GetLength(1);
            double[,] result = new double[N+extra, cols];
            for (int i=0;i<N;i++) for (int c=0;c<cols;c++) result[i,c]=arr[i,c];
            for (int i=N;i<N+extra;i++) for (int c=0;c<cols;c++) result[i,c]=arr[N-1,c];
            return result;
        }

        // Build [N,6] IMU matrix from separate arrays
        static double[,] BuildImu6(double[] ax,double[] ay,double[] az,
            double[] gx,double[] gy,double[] gz,int N)
        {
            double[,] m=new double[N,6];
            for(int i=0;i<N;i++){m[i,0]=ax[i];m[i,1]=ay[i];m[i,2]=az[i];m[i,3]=gx[i];m[i,4]=gy[i];m[i,5]=gz[i];}
            return m;
        }

        // Take first N rows of a 2D array
        static double[,] Slice2D(double[,] src, int N)
        {
            int cols=src.GetLength(1); double[,] r=new double[N,cols];
            for(int i=0;i<N;i++) for(int c=0;c<cols;c++) r[i,c]=src[i,c];
            return r;
        }

        // Numerical derivative: (x[i+1]-x[i])*fs, returns [N,3]
        static double[,] DiffScaled(double[,] src, int N, double fs)
        {
            double[,] r=new double[N,3];
            for(int i=0;i<N-1;i++) for(int c=0;c<3;c++) r[i,c]=(src[i+1,c]-src[i,c])*fs;
            for(int c=0;c<3;c++) r[N-1,c]=r[N-2,c]; // repeat last
            return r;
        }

        // Python: np.vstack([0,0,0], np.diff(pos, axis=0) * fs)
        // Row 0 = [0,0,0], rows 1..N-1 = (src[i]-src[i-1])*fs
        static double[,] DiffVstack(double[,] src, int N, double fs)
        {
            double[,] r=new double[N,3];
            // row 0 stays 0 (initialized)
            for(int i=1;i<N;i++) for(int c=0;c<3;c++) r[i,c]=(src[i,c]-src[i-1,c])*fs;
            return r;
        }

        // Percentile (mirrors numpy.percentile)
        static double Percentile(double[] data, double p)
        {
            var sorted = data.OrderBy(x=>x).ToArray();
            double idx = (p/100.0)*(sorted.Length-1);
            int lo=(int)idx; int hi=Math.Min(lo+1,sorted.Length-1);
            return sorted[lo]+(idx-lo)*(sorted[hi]-sorted[lo]);
        }

    }
}
