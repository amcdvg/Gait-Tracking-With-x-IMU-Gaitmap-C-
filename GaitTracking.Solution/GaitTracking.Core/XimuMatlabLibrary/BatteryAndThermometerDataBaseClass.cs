using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class BatteryAndThermometerDataBaseClass : TimeSeriesDataBaseClass
    {
        public double[] Battery { get; protected set; } = Array.Empty<double>();
        public double[] Thermometer { get; protected set; } = Array.Empty<double>();
        
        public string ThermometerUnits { get; protected set; } = "";
        public string BatteryUnits { get; protected set; } = "";

        protected void Import(string fileNamePrefix)
        {
            var data = ImportCSVnumeric(fileNamePrefix);
            if (data != null && data.GetLength(0) > 0)
            {
                int rows = data.GetLength(0);
                int cols = data.GetLength(1);

                Battery = new double[rows];
                Thermometer = new double[rows];

                for (int i = 0; i < rows; i++)
                {
                    if (1 < cols) Battery[i] = data[i, 1];
                    if (2 < cols) Thermometer[i] = data[i, 2];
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
