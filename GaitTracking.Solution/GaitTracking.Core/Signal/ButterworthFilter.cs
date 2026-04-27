// ButterworthFilter.cs — convenience wrappers used by GaitmapPipeline
// Delegates to GaitTracking.Core.Signal.Butterworth (FiltFilt zero-phase)
using GaitTracking.Core.Signal;

namespace GaitTracking.Core.Signal
{
    /// <summary>
    /// Stateless convenience wrappers around Butterworth + FiltFilt.
    /// Used by GaitmapPipeline for gyro-magnitude smoothing (correr).
    /// </summary>
    public static class ButterworthFilter
    {
        /// <summary>
        /// Zero-phase low-pass Butterworth filter.
        /// Mirrors: b,a = butter(order, cutHz/(fs/2), 'low'); filtfilt(b,a,signal)
        /// </summary>
        public static double[] ButterworthLowPass(double[] signal, double cutHz, double fs, int order = 2)
        {
            double wn = cutHz / (fs / 2.0);
            if (wn >= 1.0) wn = 0.999;
            if (wn <= 0.0) wn = 1e-6;
            var (b, a) = Butterworth.Butter(order, wn, "low");
            return Butterworth.FiltFilt(b, a, signal);
        }

        /// <summary>
        /// Zero-phase high-pass Butterworth filter.
        /// </summary>
        public static double[] ButterworthHighPass(double[] signal, double cutHz, double fs, int order = 1)
        {
            double wn = cutHz / (fs / 2.0);
            if (wn >= 1.0) wn = 0.999;
            if (wn <= 0.0) wn = 1e-6;
            var (b, a) = Butterworth.Butter(order, wn, "high");
            return Butterworth.FiltFilt(b, a, signal);
        }
    }
}
