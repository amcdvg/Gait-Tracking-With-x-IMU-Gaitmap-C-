using System;

namespace GaitTracking.Core.Ahrs
{
    /// <summary>
    /// Mahony AHRS algorithm — exact port of AHRS.py (line-by-line).
    /// Quaternion convention: [w, x, y, z] (scalar first), matching the original Python.
    /// </summary>
    public class AHRS
    {
        // --- Public properties matching Python attributes ---
        public double SamplePeriod { get; set; } = 1.0 / 256.0;
        /// <summary>Output orientation quaternion [w, x, y, z].</summary>
        public double[] Quaternion { get; private set; }
        public double Kp { get; set; } = 2.0;
        public double Ki { get; set; } = 0.0;
        public double KpInit { get; set; } = 200.0;
        public double InitPeriod { get; set; } = 5.0;

        // --- Private state ---
        private double[] q;           // internal conjugate of Quaternion [w, x, y, z]
        private double[] IntError;    // integral error [3]
        private double KpRamped;

        // -------------------------------------------------------------------------
        // Constructor — mirrors Python __init__ with **kwargs
        // -------------------------------------------------------------------------
        public AHRS(double samplePeriod = 1.0 / 256.0,
                    double[]? quaternion = null,
                    double kp = 2.0,
                    double ki = 0.0,
                    double kpInit = 200.0,
                    double initPeriod = 5.0)
        {
            SamplePeriod = samplePeriod;
            Kp = kp;
            Ki = ki;
            KpInit = kpInit;
            InitPeriod = initPeriod;

            if (quaternion != null)
            {
                Quaternion = (double[])quaternion.Clone();
                q = QuaternConj(Quaternion);
            }
            else
            {
                Quaternion = new double[] { 1.0, 0.0, 0.0, 0.0 };
                q = new double[] { 1.0, 0.0, 0.0, 0.0 };
            }

            IntError = new double[] { 0.0, 0.0, 0.0 };
            KpRamped = KpInit;
        }

        // -------------------------------------------------------------------------
        // Update (full 9-DOF) — not implemented in Python either
        // -------------------------------------------------------------------------
        public void Update(double[] gyroscope, double[] accelerometer, double[] magnetometer)
        {
            throw new NotImplementedException("This method is unimplemented.");
        }

        // -------------------------------------------------------------------------
        // UpdateIMU — exact translation of Python UpdateIMU
        // -------------------------------------------------------------------------
        public void UpdateIMU(double[] gyroscope, double[] accelerometer)
        {
            // --- Normalise accelerometer ---
            double norm_acc = Math.Sqrt(accelerometer[0] * accelerometer[0]
                                      + accelerometer[1] * accelerometer[1]
                                      + accelerometer[2] * accelerometer[2]);
            if (norm_acc == 0.0)
            {
                Console.WriteLine("Warning: Accelerometer magnitude is zero. Algorithm update aborted.");
                return;
            }
            double ax = accelerometer[0] / norm_acc;
            double ay = accelerometer[1] / norm_acc;
            double az = accelerometer[2] / norm_acc;

            // --- Estimated gravity direction in body frame (from current q) ---
            // v = [2*(q[1]*q[3] - q[0]*q[2]),
            //      2*(q[0]*q[1] + q[2]*q[3]),
            //      q[0]^2 - q[1]^2 - q[2]^2 + q[3]^2]
            double vx = 2.0 * (q[1] * q[3] - q[0] * q[2]);
            double vy = 2.0 * (q[0] * q[1] + q[2] * q[3]);
            double vz = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];

            // --- Error = cross(v, acc_normalised) ---
            double ex = vy * az - vz * ay;
            double ey = vz * ax - vx * az;
            double ez = vx * ay - vy * ax;

            // --- Integral error ---
            IntError[0] += ex;
            IntError[1] += ey;
            IntError[2] += ez;

            // --- Corrected gyroscope rate ---
            double rx = gyroscope[0] - (Kp * ex + Ki * IntError[0]);
            double ry = gyroscope[1] - (Kp * ey + Ki * IntError[1]);
            double rz = gyroscope[2] - (Kp * ez + Ki * IntError[2]);

            // --- Rate of change of quaternion: pDot = 0.5 * quaternProd(q, [0, rx, ry, rz]) ---
            double[] Ref_ext = new double[] { 0.0, rx, ry, rz };
            double[] pDot = QuaternProd(q, Ref_ext);
            pDot[0] *= 0.5;
            pDot[1] *= 0.5;
            pDot[2] *= 0.5;
            pDot[3] *= 0.5;

            // --- Integrate to get new quaternion ---
            q[0] += pDot[0] * SamplePeriod;
            q[1] += pDot[1] * SamplePeriod;
            q[2] += pDot[2] * SamplePeriod;
            q[3] += pDot[3] * SamplePeriod;

            // --- Normalise ---
            double norm_q = Math.Sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
            q[0] /= norm_q;
            q[1] /= norm_q;
            q[2] /= norm_q;
            q[3] /= norm_q;

            // --- Output = conjugate of internal q ---
            Quaternion = QuaternConj(q);
        }

        // -------------------------------------------------------------------------
        // Reset — mirrors Python Reset()
        // -------------------------------------------------------------------------
        public void Reset()
        {
            KpRamped = KpInit;
            IntError = new double[] { 0.0, 0.0, 0.0 };
            q = new double[] { 1.0, 0.0, 0.0, 0.0 };
        }

        // -------------------------------------------------------------------------
        // _quaternProd — mirrors Python _quaternProd (single quaternion only)
        // -------------------------------------------------------------------------
        private static double[] QuaternProd(double[] a, double[] b)
        {
            double[] ab = new double[4];
            ab[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
            ab[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
            ab[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
            ab[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
            return ab;
        }

        // -------------------------------------------------------------------------
        // _quaternConj — mirrors Python _quaternConj
        // -------------------------------------------------------------------------
        private static double[] QuaternConj(double[] q)
        {
            return new double[] { q[0], -q[1], -q[2], -q[3] };
        }
    }
}
