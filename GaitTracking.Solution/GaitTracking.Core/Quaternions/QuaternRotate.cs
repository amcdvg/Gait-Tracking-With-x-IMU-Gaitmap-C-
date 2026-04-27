namespace GaitTracking.Core.Quaternions
{
    /// <summary>
    /// Port of quaternRotate.py.
    /// Rotates vector(s) v by quaternion q using: v_rot = q * [0,v] * conj(q).
    /// </summary>
    public static class QuaternRotate
    {
        // Single vector [3] rotated by single quaternion [4 w,x,y,z] → rotated [3]
        public static double[] Rotate(double[] v, double[] q)
        {
            // v_ext = [0, v[0], v[1], v[2]]
            double[] v_ext = new double[] { 0.0, v[0], v[1], v[2] };
            double[] v0XYZ = QuaternProd.Multiply(QuaternProd.Multiply(q, v_ext), QuaternConj.Conjugate(q));
            return new double[] { v0XYZ[1], v0XYZ[2], v0XYZ[3] };
        }

        // Batch: v is Nx3, q is Nx4 → result is Nx3
        public static double[,] Rotate(double[,] v, double[,] q)
        {
            int row = v.GetLength(0);

            // v_ext = [zeros(N,1), v]  → Nx4
            double[,] v_ext = new double[row, 4];
            for (int i = 0; i < row; i++)
            {
                v_ext[i, 0] = 0.0;
                v_ext[i, 1] = v[i, 0];
                v_ext[i, 2] = v[i, 1];
                v_ext[i, 3] = v[i, 2];
            }

            // v0XYZ = quaternProd(quaternProd(q, v_ext), quaternConj(q))
            double[,] v0XYZ = QuaternProd.Multiply(QuaternProd.Multiply(q, v_ext), QuaternConj.Conjugate(q));

            // v_rot = v0XYZ[:, 1:4]
            double[,] v_rot = new double[row, 3];
            for (int i = 0; i < row; i++)
            {
                v_rot[i, 0] = v0XYZ[i, 1];
                v_rot[i, 1] = v0XYZ[i, 2];
                v_rot[i, 2] = v0XYZ[i, 3];
            }
            return v_rot;
        }
    }
}
