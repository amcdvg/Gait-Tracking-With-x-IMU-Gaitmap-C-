using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class CalBatteryAndThermometerDataClass : BatteryAndThermometerDataBaseClass
    {
        public CalBatteryAndThermometerDataClass(string fileNamePrefix, string optKey = null, double optVal = 0)
        {
            FileNameAppendage = "_CalBattAndTherm.csv";

            if (optKey == "SampleRate")
            {
                SampleRate = optVal;
            }
            else if (optKey != null)
            {
                throw new Exception("Invalid argument.");
            }

            Import(fileNamePrefix);

            ThermometerUnits = "$^\\circ$C";
            BatteryUnits = "V";
        }
    }
}
