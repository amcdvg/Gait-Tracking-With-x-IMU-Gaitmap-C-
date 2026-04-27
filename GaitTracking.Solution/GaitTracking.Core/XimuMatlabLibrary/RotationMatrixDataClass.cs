using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class RotationMatrixDataClass : TimeSeriesDataBaseClass
    {
        // 3x3xN tensor
        public double[,,] RotationMatrix { get; private set; } = new double[0, 0, 0];

        public RotationMatrixDataClass(string fileNamePrefix, string optKey = null, double optVal = 0)
        {
            FileNameAppendage = "_RotationMatrix.csv";

            if (optKey == "SampleRate")
            {
                SampleRate = optVal;
            }
            else if (optKey != null)
            {
                throw new Exception("Invalid argument.");
            }

            var data = ImportCSVnumeric(fileNamePrefix);
            if (data != null && data.GetLength(0) > 0)
            {
                int rows = data.GetLength(0);
                int cols = data.GetLength(1);

                RotationMatrix = new double[3, 3, rows];

                for (int i = 0; i < rows; i++)
                {
                    if (1 < cols) RotationMatrix[0, 0, i] = data[i, 1];
                    if (2 < cols) RotationMatrix[0, 1, i] = data[i, 2];
                    if (3 < cols) RotationMatrix[0, 2, i] = data[i, 3];
                    if (4 < cols) RotationMatrix[1, 0, i] = data[i, 4];
                    if (5 < cols) RotationMatrix[1, 1, i] = data[i, 5];
                    if (6 < cols) RotationMatrix[1, 2, i] = data[i, 6];
                    if (7 < cols) RotationMatrix[2, 0, i] = data[i, 7];
                    if (8 < cols) RotationMatrix[2, 1, i] = data[i, 8];
                    if (9 < cols) RotationMatrix[2, 2, i] = data[i, 9];
                }
                SampleRate = SampleRate;
            }
        }

        public override void Plot()
        {
            throw new Exception("This method is unimplemented.");
        }
    }
}
