namespace GaitTracking.Core.Quaternions
{
    /// <summary>Port of quaternConj.py — negate vector part of [w,x,y,z].</summary>
    public static class QuaternConj
    {
        // Single quaternion conjugate
        public static double[] Conjugate(double[] q)
        {
            return new double[] { q[0], -q[1], -q[2], -q[3] };
        }

        // Batch conjugate: Nx4 → Nx4
        public static double[,] Conjugate(double[,] q)
        {
            int rows = q.GetLength(0);
            double[,] qConj = new double[rows, 4];
            for (int i = 0; i < rows; i++)
            {
                qConj[i, 0] =  q[i, 0];
                qConj[i, 1] = -q[i, 1];
                qConj[i, 2] = -q[i, 2];
                qConj[i, 3] = -q[i, 3];
            }
            return qConj;
        }
    }
}
