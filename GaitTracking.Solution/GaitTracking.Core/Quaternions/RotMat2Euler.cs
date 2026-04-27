using System;

namespace GaitTracking.Core.Quaternions
{
    /// <summary>Port of rotMat2euler.py — rotation matrix R [3,3] or [3,3,N] → Euler [phi, theta, psi].</summary>
    public static class RotMat2Euler
    {
        // Single R [3,3] → euler [3]
        public static double[] Convert(double[,] R)
        {
            double phi   = Math.Atan2(R[2, 1], R[2, 2]);
            double theta = -Math.Atan(R[2, 0] / Math.Sqrt(1.0 - R[2, 0] * R[2, 0]));
            double psi   = Math.Atan2(R[1, 0], R[0, 0]);
            return new double[] { phi, theta, psi };
        }

        // Batch R [3,3,N] → euler Nx3
        public static double[,] Convert(double[,,] R)
        {
            int N = R.GetLength(2);
            double[,] euler = new double[N, 3];
            for (int i = 0; i < N; i++)
            {
                euler[i, 0] = Math.Atan2(R[2, 1, i], R[2, 2, i]);
                euler[i, 1] = -Math.Atan(R[2, 0, i] / Math.Sqrt(1.0 - R[2, 0, i] * R[2, 0, i]));
                euler[i, 2] = Math.Atan2(R[1, 0, i], R[0, 0, i]);
            }
            return euler;
        }
    }
}
