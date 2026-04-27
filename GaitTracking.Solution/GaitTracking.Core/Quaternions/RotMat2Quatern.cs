using System;
using MathNet.Numerics.LinearAlgebra;

namespace GaitTracking.Core.Quaternions
{
    /// <summary>
    /// Port of rotMat2quatern.py.
    /// Uses Shepperd's method (K-matrix EVD) — exact same algorithm.
    /// Input: R [3,3] single or [3,3,N] batch.
    /// Output: q [4] single or Nx4 batch. Convention [w,x,y,z].
    /// </summary>
    public static class RotMat2Quatern
    {
        // Single R [3,3] → q [4]
        public static double[] Convert(double[,] R)
        {
            // Wrap as [3,3,1] and call batch version, return row 0
            double[,,] R3d = new double[3, 3, 1];
            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++)
                    R3d[r, c, 0] = R[r, c];
            double[,] qBatch = Convert(R3d);
            return new double[] { qBatch[0, 0], qBatch[0, 1], qBatch[0, 2], qBatch[0, 3] };
        }

        // Batch R [3,3,N] → q Nx4
        public static double[,] Convert(double[,,] R)
        {
            int N = R.GetLength(2);
            double[,] q = new double[N, 4];

            // 4x4 K matrix (reused each iteration)
            var K = Matrix<double>.Build.Dense(4, 4);

            for (int i = 0; i < N; i++)
            {
                // Build K exactly as in Python (Shepperd)
                K[0, 0] = (1.0 / 3.0) * ( R[0, 0, i] - R[1, 1, i] - R[2, 2, i]);
                K[0, 1] = (1.0 / 3.0) * ( R[1, 0, i] + R[0, 1, i]);
                K[0, 2] = (1.0 / 3.0) * ( R[2, 0, i] + R[0, 2, i]);
                K[0, 3] = (1.0 / 3.0) * ( R[1, 2, i] - R[2, 1, i]);

                K[1, 0] = (1.0 / 3.0) * ( R[1, 0, i] + R[0, 1, i]);
                K[1, 1] = (1.0 / 3.0) * ( R[1, 1, i] - R[0, 0, i] - R[2, 2, i]);
                K[1, 2] = (1.0 / 3.0) * ( R[2, 1, i] + R[1, 2, i]);
                K[1, 3] = (1.0 / 3.0) * ( R[2, 0, i] - R[0, 2, i]);

                K[2, 0] = (1.0 / 3.0) * ( R[2, 0, i] + R[0, 2, i]);
                K[2, 1] = (1.0 / 3.0) * ( R[2, 1, i] + R[1, 2, i]);
                K[2, 2] = (1.0 / 3.0) * ( R[2, 2, i] - R[0, 0, i] - R[1, 1, i]);
                K[2, 3] = (1.0 / 3.0) * ( R[0, 1, i] - R[1, 0, i]);

                K[3, 0] = (1.0 / 3.0) * ( R[1, 2, i] - R[2, 1, i]);
                K[3, 1] = (1.0 / 3.0) * ( R[2, 0, i] - R[0, 2, i]);
                K[3, 2] = (1.0 / 3.0) * ( R[0, 1, i] - R[1, 0, i]);
                K[3, 3] = (1.0 / 3.0) * ( R[0, 0, i] + R[1, 1, i] + R[2, 2, i]);

                // EVD — eigh returns eigenvalues ascending; last column = principal eigenvector
                var evd = K.Evd(Symmetricity.Symmetric);
                var V = evd.EigenVectors;

                // q_raw = V[:, 3]  (last column)
                double q_raw0 = V[0, 3];
                double q_raw1 = V[1, 3];
                double q_raw2 = V[2, 3];
                double q_raw3 = V[3, 3];

                // Python: q[i,:] = [q_raw[3], q_raw[0], q_raw[1], q_raw[2]]  → [w, x, y, z]
                q[i, 0] = q_raw3;
                q[i, 1] = q_raw0;
                q[i, 2] = q_raw1;
                q[i, 3] = q_raw2;
            }
            return q;
        }
    }
}
