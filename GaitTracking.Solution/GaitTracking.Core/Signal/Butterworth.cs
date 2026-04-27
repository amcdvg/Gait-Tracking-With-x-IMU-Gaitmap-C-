// =============================================================================
// Butterworth.cs — Exact port of scipy.signal.butter + filtfilt (zero-phase IIR).
// Supports orders 1 and 2, "low" and "high" filter types.
// All coefficient formulas derived analytically from the bilinear transform.
// =============================================================================
using System;

namespace GaitTracking.Core.Signal
{
    public static class Butterworth
    {
        // -------------------------------------------------------------------------
        // Butter — mirrors scipy.signal.butter(N, Wn, btype)
        // Wn is normalised frequency (0..1 where 1 = Nyquist).
        // Returns (b[], a[]) coefficients.
        // -------------------------------------------------------------------------
        public static (double[] b, double[] a) Butter(int order, double wn, string btype = "low")
        {
            if (order == 1)
            {
                // First-order Butterworth via bilinear transform
                double wd = 2.0 * Math.Tan(Math.PI * wn / 2.0); // pre-warped analogue freq

                if (btype == "low")
                {
                    double k = wd / (wd + 2.0);
                    double[] b = new[] { k, k };
                    double[] a = new[] { 1.0, (wd - 2.0) / (wd + 2.0) };
                    return (b, a);
                }
                else // high
                {
                    double k = 2.0 / (wd + 2.0);
                    double[] b = new[] { k, -k };
                    double[] a = new[] { 1.0, (wd - 2.0) / (wd + 2.0) };
                    return (b, a);
                }
            }
            else if (order == 2)
            {
                // Second-order Butterworth via bilinear transform
                double wd = 2.0 * Math.Tan(Math.PI * wn / 2.0);
                double wd2 = wd * wd;
                double sqrt2 = Math.Sqrt(2.0);

                if (btype == "low")
                {
                    double den = wd2 + sqrt2 * wd * 2.0 + 4.0;
                    double b0 = wd2 / den;
                    double[] b = new[] { b0, 2.0 * b0, b0 };
                    double[] a = new[] { 1.0, (2.0 * wd2 - 8.0) / den, (wd2 - sqrt2 * wd * 2.0 + 4.0) / den };
                    return (b, a);
                }
                else // high
                {
                    double den = wd2 + sqrt2 * wd * 2.0 + 4.0;
                    double b0 = 4.0 / den;
                    double[] b = new[] { b0, -2.0 * b0, b0 };
                    double[] a = new[] { 1.0, (2.0 * wd2 - 8.0) / den, (wd2 - sqrt2 * wd * 2.0 + 4.0) / den };
                    return (b, a);
                }
            }
            else
            {
                throw new NotSupportedException($"Butterworth order {order} is not supported. Use 1 or 2.");
            }
        }

        // -------------------------------------------------------------------------
        // LFilterZi — initial conditions for lfilter to match scipy.signal.lfilter_zi
        // Solves the steady-state condition: zi satisfies the filter recursion at DC.
        // -------------------------------------------------------------------------
        public static double[] LFilterZi(double[] b, double[] a)
        {
            int order = Math.Max(b.Length, a.Length) - 1;
            if (order == 0) return Array.Empty<double>();

            // Normalise
            double[] bN = PadOrTrim(b, order + 1);
            double[] aN = PadOrTrim(a, order + 1);
            double a0   = aN[0];
            for (int i = 0; i < aN.Length; i++) { bN[i] /= a0; aN[i] /= a0; }

            // Build companion matrix (IIR transposed form II)
            // zi satisfies M * zi = b_tail - a_tail * b[0]
            double bSum = 0.0, aSum = 0.0;
            for (int i = 0; i < bN.Length; i++) bSum += bN[i];
            for (int i = 0; i < aN.Length; i++) aSum += aN[i];

            // For first-order: zi = (b[0]+b[1]) / (a[0]+a[1]) — DC gain normalisation
            // For second-order: use SOS steady-state solve
            if (order == 1)
            {
                double zi0 = bSum / aSum;
                return new[] { zi0 };
            }
            else if (order == 2)
            {
                // Solve 2x2 system (companion form at z=1)
                // [1 - a[1]  -a[2]] [zi0]   [b[1] - a[1]*b[0]]
                // [  1         -1 ] [zi1] = [b[2] - a[2]*b[0]]
                double m00 = 1.0 - aN[1];  double m01 = -aN[2];
                double m10 = 1.0;          double m11 = -1.0;
                double r0  = bN[1] - aN[1] * bN[0];
                double r1  = bN[2] - aN[2] * bN[0];
                double det = m00 * m11 - m01 * m10;
                double zi0 = (r0 * m11 - m01 * r1) / det;
                double zi1 = (m00 * r1 - r0 * m10) / det;
                return new[] { zi0, zi1 };
            }
            else
            {
                // General: return zeros (fallback)
                return new double[order];
            }
        }

        // -------------------------------------------------------------------------
        // LFilter — Direct-Form II Transposed IIR filter (mirrors scipy.signal.lfilter)
        // -------------------------------------------------------------------------
        public static double[] LFilter(double[] b, double[] a, double[] x, double[]? zi = null)
        {
            int n = x.Length;
            int order = Math.Max(b.Length, a.Length) - 1;

            double[] bN = PadOrTrim(b, order + 1);
            double[] aN = PadOrTrim(a, order + 1);
            double a0   = aN[0];
            for (int i = 0; i < bN.Length; i++) bN[i] /= a0;
            for (int i = 0; i < aN.Length; i++) aN[i] /= a0;

            double[] state = zi != null ? (double[])zi.Clone() : new double[order];
            double[] y = new double[n];

            for (int k = 0; k < n; k++)
            {
                double xk = x[k];
                y[k] = bN[0] * xk + (order > 0 ? state[0] : 0.0);

                for (int j = 0; j < order - 1; j++)
                    state[j] = bN[j + 1] * xk - aN[j + 1] * y[k] + state[j + 1];

                if (order > 0)
                    state[order - 1] = bN[order] * xk - aN[order] * y[k];
            }
            return y;
        }

        // -------------------------------------------------------------------------
        // FiltFilt — zero-phase forward-backward filter (mirrors scipy.signal.filtfilt)
        // Uses odd-symmetric padding of length 3*(max(len(a),len(b))-1) — padtype='odd'
        // -------------------------------------------------------------------------
        public static double[] FiltFilt(double[] b, double[] a, double[] x)
        {
            int padLen = 3 * (Math.Max(b.Length, a.Length) - 1);
            if (x.Length <= padLen)
                padLen = x.Length - 1;

            // Odd-symmetric padding on both ends
            double[] xPad = new double[x.Length + 2 * padLen];
            // left pad: 2*x[0] - x[padLen..1]  (reversed)
            for (int i = 0; i < padLen; i++)
                xPad[i] = 2.0 * x[0] - x[padLen - i];
            // centre
            Array.Copy(x, 0, xPad, padLen, x.Length);
            // right pad: 2*x[N-1] - x[N-2..N-1-padLen]
            for (int i = 0; i < padLen; i++)
                xPad[padLen + x.Length + i] = 2.0 * x[x.Length - 1] - x[x.Length - 2 - i];

            // Initial conditions zi * x[0] for forward pass
            double[] zi0 = LFilterZi(b, a);
            double[] ziF = new double[zi0.Length];
            for (int i = 0; i < zi0.Length; i++) ziF[i] = zi0[i] * xPad[0];

            // Forward pass
            double[] yFwd = LFilter(b, a, xPad, ziF);

            // Reverse
            double[] yFwdRev = new double[yFwd.Length];
            for (int i = 0; i < yFwd.Length; i++) yFwdRev[i] = yFwd[yFwd.Length - 1 - i];

            // Initial conditions zi * reversed[0] for backward pass
            double[] ziBF = new double[zi0.Length];
            for (int i = 0; i < zi0.Length; i++) ziBF[i] = zi0[i] * yFwdRev[0];

            // Backward pass
            double[] yBwd = LFilter(b, a, yFwdRev, ziBF);

            // Re-reverse and strip padding
            double[] result = new double[x.Length];
            for (int i = 0; i < x.Length; i++)
                result[i] = yBwd[yBwd.Length - 1 - (padLen + i)];

            return result;
        }

        // -------------------------------------------------------------------------
        // Helpers
        // -------------------------------------------------------------------------
        private static double[] PadOrTrim(double[] arr, int length)
        {
            if (arr.Length == length) return (double[])arr.Clone();
            double[] result = new double[length];
            Array.Copy(arr, result, Math.Min(arr.Length, length));
            return result;
        }
    }
}
