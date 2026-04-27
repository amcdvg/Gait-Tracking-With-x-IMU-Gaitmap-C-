using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class RawAnalogueInputDataClass : AnalogueInputDataBaseClass
    {
        public RawAnalogueInputDataClass(string fileNamePrefix, string optKey = null, double optVal = 0)
        {
            FileNameAppendage = "_RawAnalogueInput.csv";

            if (optKey == "SampleRate")
                SampleRate = optVal;
            else if (optKey != null)
                throw new Exception("Invalid argument.");

            Import(fileNamePrefix);
            ADCunits = "lsb";
        }
    }
}
