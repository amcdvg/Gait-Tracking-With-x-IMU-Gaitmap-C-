using System;

namespace GaitTracking.Core.Quaternions
{
    /// <summary>
    /// Port of quaternProd.py — quaternion product for single [w,x,y,z] or batch Nx4.
    /// </summary>
    public static class QuaternProd
    {
        // Single quaternion product: a * b where both are [w, x, y, z]
        public static double[] Multiply(double[] a, double[] b)
        {
            double[] ab = new double[4];
            ab[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
            ab[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
            ab[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
            ab[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
            return ab;
        }

        // Batch quaternion product: rows of a * corresponding rows of b → Nx4 result
        public static double[,] Multiply(double[,] a, double[,] b)
        {
            int rows = a.GetLength(0);
            double[,] ab = new double[rows, 4];
            for (int i = 0; i < rows; i++)
            {
                ab[i, 0] = a[i, 0] * b[i, 0] - a[i, 1] * b[i, 1] - a[i, 2] * b[i, 2] - a[i, 3] * b[i, 3];
                ab[i, 1] = a[i, 0] * b[i, 1] + a[i, 1] * b[i, 0] + a[i, 2] * b[i, 3] - a[i, 3] * b[i, 2];
                ab[i, 2] = a[i, 0] * b[i, 2] - a[i, 1] * b[i, 3] + a[i, 2] * b[i, 0] + a[i, 3] * b[i, 1];
                ab[i, 3] = a[i, 0] * b[i, 3] + a[i, 1] * b[i, 2] - a[i, 2] * b[i, 1] + a[i, 3] * b[i, 0];
            }
            return ab;
        }
    }
}
