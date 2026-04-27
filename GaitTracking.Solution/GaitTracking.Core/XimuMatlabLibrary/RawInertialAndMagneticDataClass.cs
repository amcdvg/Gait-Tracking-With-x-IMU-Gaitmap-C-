namespace GaitTracking.Core.XimuMatlabLibrary
{
    /// <summary>Port of RawInertialAndMagneticDataClass.py.</summary>
    public class RawInertialAndMagneticDataClass : InertialAndMagneticDataBaseClass
    {
        public RawInertialAndMagneticDataClass() { }

        public RawInertialAndMagneticDataClass(string fileNamePrefix, double sampleRate = 0)
        {
            FileNameAppendage = "_RawInertialAndMag.csv";

            if (sampleRate != 0)
                SampleRate = sampleRate;

            Import(fileNamePrefix);

            GyroscopeUnits     = "dps";
            AccelerometerUnits = "g";
            MagnetometerUnits  = "G";
        }
    }
}
