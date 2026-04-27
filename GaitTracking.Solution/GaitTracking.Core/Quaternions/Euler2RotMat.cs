using System;

namespace GaitTracking.Core.Quaternions
{
    /// <summary>Port of euler2rotMat.py — Euler angles (phi, theta, psi) → rotation matrix 3x3 (or 3x3xN).</summary>
    public static class Euler2RotMat
    {
        // Single angles → R [3,3]
        public static double[,] Convert(double phi, double theta, double psi)
        {
            double[,] R = new double[3, 3];
            R[0, 0] =  Math.Cos(psi) * Math.Cos(theta);
            R[0, 1] = -Math.Sin(psi) * Math.Cos(phi) + Math.Cos(psi) * Math.Sin(theta) * Math.Sin(phi);
            R[0, 2] =  Math.Sin(psi) * Math.Sin(phi) + Math.Cos(psi) * Math.Sin(theta) * Math.Cos(phi);

            R[1, 0] =  Math.Sin(psi) * Math.Cos(theta);
            R[1, 1] =  Math.Cos(psi) * Math.Cos(phi) + Math.Sin(psi) * Math.Sin(theta) * Math.Sin(phi);
            R[1, 2] = -Math.Cos(psi) * Math.Sin(phi) + Math.Sin(psi) * Math.Sin(theta) * Math.Cos(phi);

            R[2, 0] = -Math.Sin(theta);
            R[2, 1] =  Math.Cos(theta) * Math.Sin(phi);
            R[2, 2] =  Math.Cos(theta) * Math.Cos(phi);
            return R;
        }

        // Batch: phi[], theta[], psi[] → R [3,3,N]
        public static double[,,] Convert(double[] phi, double[] theta, double[] psi)
        {
            int N = phi.Length;
            double[,,] R = new double[3, 3, N];
            for (int i = 0; i < N; i++)
            {
                R[0, 0, i] =  Math.Cos(psi[i]) * Math.Cos(theta[i]);
                R[0, 1, i] = -Math.Sin(psi[i]) * Math.Cos(phi[i]) + Math.Cos(psi[i]) * Math.Sin(theta[i]) * Math.Sin(phi[i]);
                R[0, 2, i] =  Math.Sin(psi[i]) * Math.Sin(phi[i]) + Math.Cos(psi[i]) * Math.Sin(theta[i]) * Math.Cos(phi[i]);

                R[1, 0, i] =  Math.Sin(psi[i]) * Math.Cos(theta[i]);
                R[1, 1, i] =  Math.Cos(psi[i]) * Math.Cos(phi[i]) + Math.Sin(psi[i]) * Math.Sin(theta[i]) * Math.Sin(phi[i]);
                R[1, 2, i] = -Math.Cos(psi[i]) * Math.Sin(phi[i]) + Math.Sin(psi[i]) * Math.Sin(theta[i]) * Math.Cos(phi[i]);

                R[2, 0, i] = -Math.Sin(theta[i]);
                R[2, 1, i] =  Math.Cos(theta[i]) * Math.Sin(phi[i]);
                R[2, 2, i] =  Math.Cos(theta[i]) * Math.Cos(phi[i]);
            }
            return R;
        }
    }
}
