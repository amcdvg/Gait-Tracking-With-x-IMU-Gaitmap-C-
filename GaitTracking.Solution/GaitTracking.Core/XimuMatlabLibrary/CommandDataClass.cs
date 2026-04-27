using System;
using System.Globalization;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class CommandDataClass : DataBaseClass
    {
        public double[] Code { get; private set; } = Array.Empty<double>();
        public string[] Message { get; private set; } = Array.Empty<string>();

        public CommandDataClass(string fileNamePrefix)
        {
            FileNameAppendage = "_Commands.csv";

            var data = ImportCSVmixed(fileNamePrefix);
            if (data.Length >= 3)
            {
                Code = new double[data[1].Length];
                for (int i = 0; i < data[1].Length; i++)
                {
                    if (double.TryParse(data[1][i], NumberStyles.Any, CultureInfo.InvariantCulture, out double val))
                        Code[i] = val;
                }
                Message = data[2];
            }
        }
    }
}
