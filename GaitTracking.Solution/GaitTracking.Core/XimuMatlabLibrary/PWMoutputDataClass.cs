using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class PWMoutputDataClass : DataBaseClass
    {
        public double[] AX0 { get; private set; } = Array.Empty<double>();
        public double[] AX2 { get; private set; } = Array.Empty<double>();
        public double[] AX4 { get; private set; } = Array.Empty<double>();
        public double[] AX6 { get; private set; } = Array.Empty<double>();

        public PWMoutputDataClass(string fileNamePrefix)
        {
            FileNameAppendage = "_PWMoutput.csv";

            var data = ImportCSVnumeric(fileNamePrefix);
            if (data != null && data.GetLength(0) > 0)
            {
                int rows = data.GetLength(0);
                int cols = data.GetLength(1);

                AX0 = new double[rows];
                AX2 = new double[rows];
                AX4 = new double[rows];
                AX6 = new double[rows];

                for (int i = 0; i < rows; i++)
                {
                    if (1 < cols) AX0[i] = data[i, 1];
                    if (2 < cols) AX2[i] = data[i, 2];
                    if (3 < cols) AX4[i] = data[i, 3];
                    if (4 < cols) AX6[i] = data[i, 4];
                }
            }
        }
    }
}
