using System;
using System.Collections.Generic;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class DateTimeDataClass : TimeSeriesDataBaseClass
    {
        public List<string> String { get; private set; } = new List<string>();
        public double[,] Vector { get; private set; } = new double[0, 0];
        public double[] Serial { get; private set; } = Array.Empty<double>();

        public DateTimeDataClass(string fileNamePrefix, string optKey = null, double optVal = 0)
        {
            FileNameAppendage = "_DateTime.csv";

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
                Vector = new double[rows, 6];
                for (int i = 0; i < rows; i++)
                {
                    for (int j = 0; j < 6; j++)
                    {
                        if (j + 1 < data.GetLength(1))
                            Vector[i, j] = data[i, j + 1];
                    }
                }

                String = new List<string>(rows);
                Serial = new double[rows];
                for (int i = 0; i < rows; i++)
                {
                    try
                    {
                        int y = (int)Vector[i, 0];
                        int m = (int)Vector[i, 1];
                        int d = (int)Vector[i, 2];
                        int h = (int)Vector[i, 3];
                        int mn = (int)Vector[i, 4];
                        int s = (int)Vector[i, 5];
                        var dt = new DateTime(y, m, d, h, mn, s);
                        String.Add(dt.ToString("dd-MMM-yyyy HH:mm:ss", System.Globalization.CultureInfo.InvariantCulture));
                        // Approximate datenum
                        Serial[i] = dt.ToOADate(); 
                    }
                    catch
                    {
                        String.Add("");
                        Serial[i] = 0;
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
