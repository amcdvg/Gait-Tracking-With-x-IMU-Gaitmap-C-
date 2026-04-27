using System;

namespace GaitTracking.Core.Quaternions
{
    /// <summary>Port of quatern2euler.py — quaternion [w,x,y,z] Nx4 → Euler [phi,theta,psi] Nx3.</summary>
    public static class Quatern2Euler
    {
        public static double[,] Convert(double[,] q)
        {
            int N = q.GetLength(0);

            // Construct required rotation matrix elements (vectorised, same as Python)
            double[] R11 = new double[N];
            double[] R21 = new double[N];
            double[] R31 = new double[N];
            double[] R32 = new double[N];
            double[] R33 = new double[N];

            for (int i = 0; i < N; i++)
            {
                R11[i] = 2 * q[i, 0] * q[i, 0] - 1 + 2 * q[i, 1] * q[i, 1];
                R21[i] = 2 * (q[i, 1] * q[i, 2] - q[i, 0] * q[i, 3]);
                R31[i] = 2 * (q[i, 1] * q[i, 3] + q[i, 0] * q[i, 2]);
                R32[i] = 2 * (q[i, 2] * q[i, 3] - q[i, 0] * q[i, 1]);
                R33[i] = 2 * q[i, 0] * q[i, 0] - 1 + 2 * q[i, 3] * q[i, 3];
            }

            double[,] euler = new double[N, 3];
            for (int i = 0; i < N; i++)
            {
                euler[i, 0] = Math.Atan2(R32[i], R33[i]);                              // phi
                euler[i, 1] = -Math.Atan(R31[i] / Math.Sqrt(1 - R31[i] * R31[i]));   // theta
                euler[i, 2] = Math.Atan2(R21[i], R11[i]);                              // psi
            }
            return euler;
        }
    }
}
