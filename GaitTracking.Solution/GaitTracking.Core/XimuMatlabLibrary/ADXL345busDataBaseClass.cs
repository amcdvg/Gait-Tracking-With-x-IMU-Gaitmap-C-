using System;
using System.Collections.Generic;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class ADXL345busDataBaseClass : TimeSeriesDataBaseClass
    {
        public Dictionary<string, double[]> ADXL345A { get; private set; }
        public Dictionary<string, double[]> ADXL345B { get; private set; }
        public Dictionary<string, double[]> ADXL345C { get; private set; }
        public Dictionary<string, double[]> ADXL345D { get; private set; }
        
        public string AccelerometerUnits { get; protected set; } = "";

        public ADXL345busDataBaseClass()
        {
            ADXL345A = new Dictionary<string, double[]> { { "X", Array.Empty<double>() }, { "Y", Array.Empty<double>() }, { "Z", Array.Empty<double>() } };
            ADXL345B = new Dictionary<string, double[]> { { "X", Array.Empty<double>() }, { "Y", Array.Empty<double>() }, { "Z", Array.Empty<double>() } };
            ADXL345C = new Dictionary<string, double[]> { { "X", Array.Empty<double>() }, { "Y", Array.Empty<double>() }, { "Z", Array.Empty<double>() } };
            ADXL345D = new Dictionary<string, double[]> { { "X", Array.Empty<double>() }, { "Y", Array.Empty<double>() }, { "Z", Array.Empty<double>() } };
        }

        protected void Import(string fileNamePrefix)
        {
            var data = ImportCSVnumeric(fileNamePrefix);
            if (data != null && data.GetLength(0) > 0)
            {
                int rows = data.GetLength(0);
                int cols = data.GetLength(1);

                ADXL345A["X"] = new double[rows]; ADXL345A["Y"] = new double[rows]; ADXL345A["Z"] = new double[rows];
                ADXL345B["X"] = new double[rows]; ADXL345B["Y"] = new double[rows]; ADXL345B["Z"] = new double[rows];
                ADXL345C["X"] = new double[rows]; ADXL345C["Y"] = new double[rows]; ADXL345C["Z"] = new double[rows];
                ADXL345D["X"] = new double[rows]; ADXL345D["Y"] = new double[rows]; ADXL345D["Z"] = new double[rows];

                for (int i = 0; i < rows; i++)
                {
                    if (1 < cols) ADXL345A["X"][i] = data[i, 1];
                    if (2 < cols) ADXL345A["Y"][i] = data[i, 2];
                    if (3 < cols) ADXL345A["Z"][i] = data[i, 3];
                    if (4 < cols) ADXL345B["X"][i] = data[i, 4];
                    if (5 < cols) ADXL345B["Y"][i] = data[i, 5];
                    if (6 < cols) ADXL345B["Z"][i] = data[i, 6];
                    if (7 < cols) ADXL345C["X"][i] = data[i, 7];
                    if (8 < cols) ADXL345C["Y"][i] = data[i, 8];
                    if (9 < cols) ADXL345C["Z"][i] = data[i, 9];
                    if (10 < cols) ADXL345D["X"][i] = data[i, 10];
                    if (11 < cols) ADXL345D["Y"][i] = data[i, 11];
                    if (12 < cols) ADXL345D["Z"][i] = data[i, 12];
                }
                SampleRate = SampleRate;
            }
        }

        public override void Plot() { }
    }
}
