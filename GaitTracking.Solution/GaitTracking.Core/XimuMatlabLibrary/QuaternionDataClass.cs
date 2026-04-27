using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class QuaternionDataClass : TimeSeriesDataBaseClass
    {
        public double[,] Quaternion { get; private set; } = new double[0, 0];

        public QuaternionDataClass(string fileNamePrefix, string optKey = null, double optVal = 0)
        {
            FileNameAppendage = "_Quaternion.csv";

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

                Quaternion = new double[rows, 4];

                for (int i = 0; i < rows; i++)
                {
                    for (int j = 0; j < 4; j++)
                    {
                        if (j + 1 < cols)
                            Quaternion[i, j] = data[i, j + 1];
                    }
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
