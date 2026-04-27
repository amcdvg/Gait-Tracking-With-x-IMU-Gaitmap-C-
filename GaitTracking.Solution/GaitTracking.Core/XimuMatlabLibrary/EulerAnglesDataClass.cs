using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class EulerAnglesDataClass : TimeSeriesDataBaseClass
    {
        public double[] Phi { get; private set; } = Array.Empty<double>();
        public double[] Theta { get; private set; } = Array.Empty<double>();
        public double[] Psi { get; private set; } = Array.Empty<double>();

        public EulerAnglesDataClass(string fileNamePrefix, string optKey = null, double optVal = 0)
        {
            FileNameAppendage = "_EulerAngles.csv";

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

                Phi = new double[rows];
                Theta = new double[rows];
                Psi = new double[rows];

                for (int i = 0; i < rows; i++)
                {
                    if (1 < cols) Phi[i] = data[i, 1];
                    if (2 < cols) Theta[i] = data[i, 2];
                    if (3 < cols) Psi[i] = data[i, 3];
                }
                SampleRate = SampleRate;
            }
        }

        public override void Plot()
        {
            // Omitted
        }
    }
}
