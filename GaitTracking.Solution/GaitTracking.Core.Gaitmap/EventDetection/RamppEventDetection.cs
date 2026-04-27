// =============================================================================
// RamppEventDetection.cs — Exact port of gaitmap RamppEventDetection + HerzerEventDetection
// Source: _event_detection_mixin.py + _herzer_event_detection.py
// Uses the same stride-based search logic (min_vel = lowest gyr energy window).
// =============================================================================
using System;
using System.Collections.Generic;
using System.Linq;
using GaitTracking.Core.Signal;

namespace GaitTracking.Core.Gaitmap.EventDetection
{
    /// <summary>Represents one stride event entry (start, end, ic, tc, min_vel).</summary>
    public class StrideEvent
    {
        public int    SId    { get; set; }
        public int    Start  { get; set; }
        public int    End    { get; set; }
        public double Ic     { get; set; } = double.NaN;
        public double Tc     { get; set; } = double.NaN;
        public double MinVel { get; set; } = double.NaN;
        public double PreIc  { get; set; } = double.NaN;
    }

    /// <summary>
    /// Port of RamppEventDetection / HerzerEventDetection.
    /// Input: data [N,6] (acc_x,acc_y,acc_z,gyr_x,gyr_y,gyr_z) in body-frame convention.
    ///        strideList: list of (start, end) sample ranges (from segmentation).
    /// Output: MinVelEventList_ — list of StrideEvent (stride borders aligned to min_vel).
    /// </summary>
    public class RamppEventDetection
    {
        // ---- Parameters (exact Python defaults) ----
        public double[] IcSearchRegionMs     { get; set; } = new[] { 80.0, 50.0 };
        public double MinVelSearchWinSizeMs  { get; set; } = 100.0;
        public bool   EnforceConsistency     { get; set; } = true;

        // ---- Results ----
        public List<StrideEvent> MinVelEventList_       { get; private set; } = new();
        public List<StrideEvent> SegmentedEventList_    { get; private set; } = new();

        // ---- Input state ----
        public double[,]? Data           { get; private set; }
        public double      SamplingRateHz { get; private set; }

        // -------------------------------------------------------------------------
        // Detect — mirrors _EventDetectionMixin.detect + _detect_single_dataset
        // data [N,6]: acc_x,acc_y,acc_z, gyr_x,gyr_y,gyr_z  (body frame)
        // strideList: list of (start, end) — one entry = one stride
        // -------------------------------------------------------------------------
        public RamppEventDetection Detect(
            double[,] data,
            List<(int start, int end)> strideList,
            double samplingRateHz)
        {
            Data = data;
            SamplingRateHz = samplingRateHz;

            int N = data.GetLength(0);
            int minVelWinSamples = Math.Max(3, (int)Math.Round(samplingRateHz * MinVelSearchWinSizeMs / 1000.0));

            // Extract columns (body frame: pa=0, ml=1, si=2 for acc; pa=3, ml=4, si=5 for gyr)
            double[] gyrMl  = Col(data, 4);  // gyr_ml = col 4
            double[] accPa  = Col(data, 0);  // acc_pa = col 0
            double[][] gyrAll = new[] { Col(data,3), Col(data,4), Col(data,5) };

            // No lowpass filter by default in RamppEventDetection
            double[] accPaInv = accPa.Select(v => -v).ToArray(); // invert as in Python

            var segmented = new List<StrideEvent>();
            for (int sIdx = 0; sIdx < strideList.Count; sIdx++)
            {
                var (start, end) = strideList[sIdx];
                end = Math.Min(end, N);
                if (end <= start) continue;
                int duration = end - start;

                // gyr section [start:end, all axes] for min_vel
                int len = end - start;
                double[,] gyrSec = new double[len, 3];
                for (int i = 0; i < len; i++)
                    for (int c = 0; c < 3; c++)
                        gyrSec[i, c] = data[start + i, 3 + c];

                double[] gyrMlSec  = Slice(gyrMl,  start, end);
                double[] accPaInvSec = Slice(accPaInv, start, end);
                double[] gyrMlGrad = Gradient(gyrMlSec);

                // TC: search around stride start ±25%
                int tcStart = Math.Max(0, (int)(start - 0.25 * duration));
                int tcEnd   = (int)(start + 0.25 * duration);
                double[] gyrMlTcSec = Slice(gyrMl, tcStart, Math.Min(tcEnd, N));

                double ic     = DetectIc(gyrMlSec, accPaInvSec, gyrMlGrad, IcSearchRegionMs, samplingRateHz);
                double tc     = tcStart + DetectTc(gyrMlTcSec);
                double minVel = start   + DetectMinVelGyrEnergy(gyrSec, minVelWinSamples);

                segmented.Add(new StrideEvent
                {
                    SId    = sIdx,
                    Start  = start,
                    End    = end,
                    Ic     = double.IsNaN(ic) ? double.NaN : start + ic,
                    Tc     = tc,
                    MinVel = minVel
                });
            }

            SegmentedEventList_ = segmented;

            // Convert segmented → min_vel stride list (mirrors _segmented_stride_list_to_min_vel)
            MinVelEventList_ = SegmentedToMinVel(segmented);
            return this;
        }

        // =========================================================================
        // _detect_min_vel_gyr_energy — exact port
        // gyrSec: [len, 3]  minVelWin: window in samples
        // =========================================================================
        private static double DetectMinVelGyrEnergy(double[,] gyrSec, int winLen)
        {
            int len = gyrSec.GetLength(0);
            if (winLen >= len) winLen = Math.Max(1, len - 1);

            // energy = norm(gyr, axis=1)^2
            double[] energy = new double[len];
            for (int i = 0; i < len; i++)
                for (int c = 0; c < 3; c++)
                    energy[i] += gyrSec[i, c] * gyrSec[i, c];

            // sliding_window_view of energy with overlap = winLen-1
            int nWin = len - winLen + 1;
            double[] winSums = new double[nWin];
            // prefix sum for fast window sums
            double[] prefix = new double[len + 1];
            for (int i = 0; i < len; i++) prefix[i+1] = prefix[i] + energy[i];
            for (int w = 0; w < nWin; w++) winSums[w] = prefix[w + winLen] - prefix[w];

            int minWin = 0;
            for (int w = 1; w < nWin; w++) if (winSums[w] < winSums[minWin]) minWin = w;

            return minWin + winLen / 2.0;
        }

        // =========================================================================
        // _detect_tc — exact port of Python _detect_tc
        // Python: np.where(np.diff(np.signbit(gyr_ml)))[0][0]
        //         → first index where sign changes (i.e. first zero-crossing)
        // =========================================================================
        private static double DetectTc(double[] gyrMlSec)
        {
            if (gyrMlSec.Length < 2) return double.NaN;
            // np.signbit(x) = x < 0; np.diff detects changes in sign
            for (int i = 0; i < gyrMlSec.Length - 1; i++)
                if ((gyrMlSec[i] < 0) != (gyrMlSec[i + 1] < 0))
                    return i;
            return double.NaN;
        }

        // =========================================================================
        // _detect_ic — exact port of _rampp_event_detection.py
        // Returns local index within stride; caller adds 'start'.
        // =========================================================================
        private static double DetectIc(
            double[] gyrMlSec, double[] accPaInvSec, double[] gyrMlGrad, double[] icSearchRegionMs, double sampHz)
        {
            int n = gyrMlSec.Length;
            if (n == 0) return double.NaN;

            // searchRegion = (argmax(gyr_ml), int(0.6 * N))
            int argMaxGyr = 0;
            double maxGyr = gyrMlSec[0];
            for (int i = 1; i < n; i++) if (gyrMlSec[i] > maxGyr) { maxGyr = gyrMlSec[i]; argMaxGyr = i; }

            int searchRegionStart = argMaxGyr;
            int searchRegionEnd = (int)(0.6 * n);

            if (searchRegionEnd - searchRegionStart <= 0) return double.NaN;

            // refined_search_region_start = searchRegionStart + argmin(gyr_ml_grad[searchRegionStart : searchRegionEnd])
            int minGradIdx = searchRegionStart;
            double minGrad = gyrMlGrad[searchRegionStart];
            for (int i = searchRegionStart + 1; i < searchRegionEnd; i++)
            {
                if (gyrMlGrad[i] < minGrad) { minGrad = gyrMlGrad[i]; minGradIdx = i; }
            }
            int refinedStart = minGradIdx;

            // refined_search_region_end = refinedStart + argmax(gyr_ml_grad[refinedStart : searchRegionEnd])
            int maxGradIdx = refinedStart;
            double maxGrad = gyrMlGrad[refinedStart];
            for (int i = refinedStart + 1; i < searchRegionEnd; i++)
            {
                if (gyrMlGrad[i] > maxGrad) { maxGrad = gyrMlGrad[i]; maxGradIdx = i; }
            }
            int refinedEnd = maxGradIdx;

            if (refinedEnd - refinedStart <= 0) return double.NaN;

            // heel_strike_candidate = refinedStart + argmin(gyr_ml[refinedStart : refinedEnd])
            int hsCandidate = refinedStart;
            double minGyr = gyrMlSec[refinedStart];
            for (int i = refinedStart + 1; i < refinedEnd; i++)
            {
                if (gyrMlSec[i] < minGyr) { minGyr = gyrMlSec[i]; hsCandidate = i; }
            }

            // Acc search window in samples
            int icSearchSamples0 = (int)Math.Round(icSearchRegionMs[0] / 1000.0 * sampHz);
            int icSearchSamples1 = (int)Math.Round(icSearchRegionMs[1] / 1000.0 * sampHz);

            int accSearchStart = Math.Max(0, hsCandidate - icSearchSamples0);
            int accSearchEnd = Math.Min(n, hsCandidate + icSearchSamples1);

            if (accSearchEnd - accSearchStart <= 0) return double.NaN;

            // IC = accSearchStart + argmin(acc_pa_inv[accSearchStart : accSearchEnd])
            int icIdx = accSearchStart;
            double minAcc = accPaInvSec[accSearchStart];
            for (int i = accSearchStart + 1; i < accSearchEnd; i++)
            {
                if (accPaInvSec[i] < minAcc) { minAcc = accPaInvSec[i]; icIdx = i; }
            }

            return icIdx;
        }

        // =========================================================================
        // _segmented_stride_list_to_min_vel_single_sensor
        // Converts segmented strides → min_vel aligned strides (start=min_vel_prev, end=min_vel_cur)
        // =========================================================================
        private static List<StrideEvent> SegmentedToMinVel(List<StrideEvent> seg)
        {
            var result = new List<StrideEvent>();
            for (int i = 1; i < seg.Count; i++)
            {
                if (double.IsNaN(seg[i-1].MinVel) || double.IsNaN(seg[i].MinVel)) continue;
                // check continuity: seg[i].Start == seg[i-1].End
                if (seg[i].Start != seg[i-1].End) continue;

                result.Add(new StrideEvent
                {
                    SId    = i - 1,
                    Start  = (int)seg[i-1].MinVel,
                    End    = (int)seg[i].MinVel,
                    Ic     = seg[i].Ic,
                    Tc     = seg[i].Tc,
                    MinVel = seg[i].MinVel,
                    PreIc  = seg[i-1].Ic
                });
            }
            return result;
        }

        // =========================================================================
        // Helpers
        // =========================================================================
        private static double[] Col(double[,] m, int c)
        { int n=m.GetLength(0); var v=new double[n]; for(int i=0;i<n;i++) v[i]=m[i,c]; return v; }

        private static double[] Slice(double[] v, int start, int end)
        { int len=end-start; var r=new double[len]; Array.Copy(v,start,r,0,len); return r; }

        private static double[] Gradient(double[] v)
        {
            int n = v.Length;
            double[] g = new double[n];
            if (n == 0) return g;
            if (n == 1) { g[0]=0; return g; }
            g[0]   = v[1] - v[0];
            g[n-1] = v[n-1] - v[n-2];
            for (int i = 1; i < n-1; i++) g[i] = (v[i+1] - v[i-1]) / 2.0;
            return g;
        }
    }
}
