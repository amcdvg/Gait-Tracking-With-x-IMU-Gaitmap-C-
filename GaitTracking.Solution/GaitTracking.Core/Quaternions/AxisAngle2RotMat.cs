using System;

namespace GaitTracking.Core.Quaternions
{
    /// <summary>Port of axisAngle2rotMat.py — axis-angle → rotation matrix 3x3 (or 3x3xN).</summary>
    public static class AxisAngle2RotMat
    {
        // Single: axis [3], angle scalar → R [3,3]
        public static double[,] Convert(double[] axis, double angle)
        {
            double kx = axis[0];
            double ky = axis[1];
            double kz = axis[2];
            double cT = Math.Cos(angle);
            double sT = Math.Sin(angle);
            double vT = 1.0 - cT;

            double[,] R = new double[3, 3];
            R[0, 0] = kx * kx * vT + cT;
            R[0, 1] = kx * ky * vT - kz * sT;
            R[0, 2] = kx * kz * vT + ky * sT;

            R[1, 0] = kx * ky * vT + kz * sT;
            R[1, 1] = ky * ky * vT + cT;
            R[1, 2] = ky * kz * vT - kx * sT;

            R[2, 0] = kx * kz * vT - ky * sT;
            R[2, 1] = ky * kz * vT + kx * sT;
            R[2, 2] = kz * kz * vT + cT;
            return R;
        }

        // Batch: axis Nx3, angle N → R [3,3,N]
        public static double[,,] Convert(double[,] axis, double[] angle)
        {
            int N = angle.Length;
            double[,,] R = new double[3, 3, N];
            for (int i = 0; i < N; i++)
            {
                double kx = axis[i, 0];
                double ky = axis[i, 1];
                double kz = axis[i, 2];
                double cT = Math.Cos(angle[i]);
                double sT = Math.Sin(angle[i]);
                double vT = 1.0 - cT;

                R[0, 0, i] = kx * kx * vT + cT;
                R[0, 1, i] = kx * ky * vT - kz * sT;
                R[0, 2, i] = kx * kz * vT + ky * sT;

                R[1, 0, i] = kx * ky * vT + kz * sT;
                R[1, 1, i] = ky * ky * vT + cT;
                R[1, 2, i] = ky * kz * vT - kx * sT;

                R[2, 0, i] = kx * kz * vT - ky * sT;
                R[2, 1, i] = ky * kz * vT + kx * sT;
                R[2, 2, i] = kz * kz * vT + cT;
            }
            return R;
        }
    }
}
