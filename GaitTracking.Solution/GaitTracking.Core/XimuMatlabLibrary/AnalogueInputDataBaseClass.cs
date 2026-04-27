using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class AnalogueInputDataBaseClass : TimeSeriesDataBaseClass
    {
        public double[] AX0 { get; private set; } = Array.Empty<double>();
        public double[] AX1 { get; private set; } = Array.Empty<double>();
        public double[] AX2 { get; private set; } = Array.Empty<double>();
        public double[] AX3 { get; private set; } = Array.Empty<double>();
        public double[] AX4 { get; private set; } = Array.Empty<double>();
        public double[] AX5 { get; private set; } = Array.Empty<double>();
        public double[] AX6 { get; private set; } = Array.Empty<double>();
        public double[] AX7 { get; private set; } = Array.Empty<double>();
        
        public string ADCunits { get; protected set; } = "";

        protected void Import(string fileNamePrefix)
        {
            var data = ImportCSVnumeric(fileNamePrefix);
            if (data != null && data.GetLength(0) > 0)
            {
                int rows = data.GetLength(0);
                int cols = data.GetLength(1);

                AX0 = new double[rows]; AX1 = new double[rows]; AX2 = new double[rows]; AX3 = new double[rows];
                AX4 = new double[rows]; AX5 = new double[rows]; AX6 = new double[rows]; AX7 = new double[rows];

                for (int i = 0; i < rows; i++)
                {
                    if (1 < cols) AX0[i] = data[i, 1];
                    if (2 < cols) AX1[i] = data[i, 2];
                    if (3 < cols) AX2[i] = data[i, 3];
                    if (4 < cols) AX3[i] = data[i, 4];
                    if (5 < cols) AX4[i] = data[i, 5];
                    if (6 < cols) AX5[i] = data[i, 6];
                    if (7 < cols) AX6[i] = data[i, 7];
                    if (8 < cols) AX7[i] = data[i, 8];
                }
                SampleRate = SampleRate;
            }
        }

        public override void Plot() { }
    }
}
