using System;

namespace GaitTracking.Core.Quaternions
{
    /// <summary>Port of axisAngle2quatern.py — axis-angle → quaternion [w,x,y,z].</summary>
    public static class AxisAngle2Quatern
    {
        // Single: axis [3], angle scalar → q [4]
        public static double[] Convert(double[] axis, double angle)
        {
            double q0 =  Math.Cos(angle / 2.0);
            double q1 = -axis[0] * Math.Sin(angle / 2.0);
            double q2 = -axis[1] * Math.Sin(angle / 2.0);
            double q3 = -axis[2] * Math.Sin(angle / 2.0);
            return new double[] { q0, q1, q2, q3 };
        }

        // Batch: axis Nx3, angle N → q Nx4
        public static double[,] Convert(double[,] axis, double[] angle)
        {
            int N = angle.Length;
            double[,] q = new double[N, 4];
            for (int i = 0; i < N; i++)
            {
                double halfAngle = angle[i] / 2.0;
                double cosH = Math.Cos(halfAngle);
                double sinH = Math.Sin(halfAngle);
                q[i, 0] =  cosH;
                q[i, 1] = -axis[i, 0] * sinH;
                q[i, 2] = -axis[i, 1] * sinH;
                q[i, 3] = -axis[i, 2] * sinH;
            }
            return q;
        }
    }
}
