using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class RawBatteryAndThermometerDataClass : BatteryAndThermometerDataBaseClass
    {
        public RawBatteryAndThermometerDataClass(string fileNamePrefix, string optKey = null, double optVal = 0)
        {
            FileNameAppendage = "_RawBattAndTherm.csv";

            if (optKey == "SampleRate")
            {
                SampleRate = optVal;
            }
            else if (optKey != null)
            {
                throw new Exception("Invalid argument.");
            }

            Import(fileNamePrefix);

            ThermometerUnits = "lsb";
            BatteryUnits = "lsb";
        }
    }
}
