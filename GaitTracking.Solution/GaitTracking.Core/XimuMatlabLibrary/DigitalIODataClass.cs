using System;
using System.Collections.Generic;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class DigitalIODataClass : TimeSeriesDataBaseClass
    {
        public Dictionary<string, double[]> Direction { get; private set; }
        public Dictionary<string, double[]> State { get; private set; }

        public DigitalIODataClass(string fileNamePrefix, string optKey = null, double optVal = 0)
        {
            FileNameAppendage = "_DigitalIO.csv";
            
            Direction = new Dictionary<string, double[]>();
            State = new Dictionary<string, double[]>();
            string[] keys = { "AX0", "AX1", "AX2", "AX3", "AX4", "AX5", "AX6", "AX7" };
            foreach (var key in keys)
            {
                Direction[key] = Array.Empty<double>();
                State[key] = Array.Empty<double>();
            }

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

                for (int k = 0; k < 8; k++)
                {
                    Direction[keys[k]] = new double[rows];
                    State[keys[k]] = new double[rows];
                    
                    for (int i = 0; i < rows; i++)
                    {
                        if (k + 1 < cols) Direction[keys[k]][i] = data[i, k + 1];
                        if (k + 9 < cols) State[keys[k]][i] = data[i, k + 9];
                    }
                }
                SampleRate = SampleRate;
            }
        }

        public override void Plot()
        {
            // Omitted since Plot is not required for the port
        }
    }
}
