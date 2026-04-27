namespace GaitTracking.Core.XimuMatlabLibrary
{
    /// <summary>Port of CalInertialAndMagneticDataClass.py.</summary>
    public class CalInertialAndMagneticDataClass : InertialAndMagneticDataBaseClass
    {
        public CalInertialAndMagneticDataClass() { }

        public CalInertialAndMagneticDataClass(string fileNamePrefix, double sampleRate = 0)
        {
            FileNameAppendage = "_CalInertialAndMag.csv";

            if (sampleRate != 0)
                SampleRate = sampleRate;

            Import(fileNamePrefix);

            // Units — same as Python
            GyroscopeUnits    = "°/s";
            AccelerometerUnits = "g";
            MagnetometerUnits  = "G";
        }
    }
}
