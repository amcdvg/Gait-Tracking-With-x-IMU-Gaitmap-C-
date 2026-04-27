using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class RawADXL345busDataClass : ADXL345busDataBaseClass
    {
        public RawADXL345busDataClass(string fileNamePrefix, string optKey = null, double optVal = 0)
        {
            FileNameAppendage = "_RawADXL345bus.csv";

            if (optKey == "SampleRate")
                SampleRate = optVal;
            else if (optKey != null)
                throw new Exception("Invalid argument.");

            Import(fileNamePrefix);
            AccelerometerUnits = "g";
        }
    }
}
