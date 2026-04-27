using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class CalAnalogueInputDataClass : AnalogueInputDataBaseClass
    {
        public CalAnalogueInputDataClass(string fileNamePrefix, string optKey = null, double optVal = 0)
        {
            FileNameAppendage = "_CalAnalogueInput.csv";

            if (optKey == "SampleRate")
                SampleRate = optVal;
            else if (optKey != null)
                throw new Exception("Invalid argument.");

            Import(fileNamePrefix);
            ADCunits = "V";
        }
    }
}
