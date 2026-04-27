using System;

namespace GaitTracking.Core.Quaternions
{
    /// <summary>
    /// Port of quatern2rotMat.py.
    /// Input: q Nx4 (or single 4). Convention: [w, x, y, z].
    /// Output: 3x3xN rotation matrix (stored as double[3,3,N] or double[3,3] for single).
    /// </summary>
    public static class Quatern2RotMat
    {
        // Single quaternion [w,x,y,z] → 3x3 rotation matrix
        public static double[,] Convert(double[] q)
        {
            double[,] R = new double[3, 3];
            R[0, 0] = 2 * q[0] * q[0] - 1 + 2 * q[1] * q[1];
            R[0, 1] = 2 * (q[1] * q[2] + q[0] * q[3]);
            R[0, 2] = 2 * (q[1] * q[3] - q[0] * q[2]);

            R[1, 0] = 2 * (q[1] * q[2] - q[0] * q[3]);
            R[1, 1] = 2 * q[0] * q[0] - 1 + 2 * q[2] * q[2];
            R[1, 2] = 2 * (q[2] * q[3] + q[0] * q[1]);

            R[2, 0] = 2 * (q[1] * q[3] + q[0] * q[2]);
            R[2, 1] = 2 * (q[2] * q[3] - q[0] * q[1]);
            R[2, 2] = 2 * q[0] * q[0] - 1 + 2 * q[3] * q[3];
            return R;
        }

        // Batch: q is Nx4 → R is [3,3,N] stored as double[rows,3,3] (transposed for C# convenience)
        // We match Python's R[row,col,sample] = double[3,3,N] by using double[N][3,3]
        public static double[][,] Convert(double[,] q)
        {
            int rows = q.GetLength(0);
            double[][,] R = new double[rows][,];
            for (int i = 0; i < rows; i++)
            {
                double[] qi = new double[] { q[i, 0], q[i, 1], q[i, 2], q[i, 3] };
                R[i] = Convert(qi);
            }
            return R;
        }

        /// <summary>
        /// Returns a flat 3D array [3,3,N] matching Python's np.zeros((3,3,rows)) convention.
        /// Access: R[row, col, sample].
        /// </summary>
        public static double[,,] ConvertToFlat3D(double[,] q)
        {
            int N = q.GetLength(0);
            double[,,] R = new double[3, 3, N];
            for (int i = 0; i < N; i++)
            {
                R[0, 0, i] = 2 * q[i, 0] * q[i, 0] - 1 + 2 * q[i, 1] * q[i, 1];
                R[0, 1, i] = 2 * (q[i, 1] * q[i, 2] + q[i, 0] * q[i, 3]);
                R[0, 2, i] = 2 * (q[i, 1] * q[i, 3] - q[i, 0] * q[i, 2]);

                R[1, 0, i] = 2 * (q[i, 1] * q[i, 2] - q[i, 0] * q[i, 3]);
                R[1, 1, i] = 2 * q[i, 0] * q[i, 0] - 1 + 2 * q[i, 2] * q[i, 2];
                R[1, 2, i] = 2 * (q[i, 2] * q[i, 3] + q[i, 0] * q[i, 1]);

                R[2, 0, i] = 2 * (q[i, 1] * q[i, 3] + q[i, 0] * q[i, 2]);
                R[2, 1, i] = 2 * (q[i, 2] * q[i, 3] - q[i, 0] * q[i, 1]);
                R[2, 2, i] = 2 * q[i, 0] * q[i, 0] - 1 + 2 * q[i, 3] * q[i, 3];
            }
            return R;
        }
    }
}
