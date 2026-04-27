using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    /// <summary>
    /// Port of InertialAndMagneticDataBaseClass.py.
    /// Holds Gyroscope, Accelerometer, Magnetometer X/Y/Z arrays.
    /// </summary>
    public abstract class InertialAndMagneticDataBaseClass : TimeSeriesDataBaseClass
    {
        // Gyroscope [X, Y, Z] — matches Python dict {'X':[], 'Y':[], 'Z':[]}
        public double[] GyroscopeX { get; protected set; } = Array.Empty<double>();
        public double[] GyroscopeY { get; protected set; } = Array.Empty<double>();
        public double[] GyroscopeZ { get; protected set; } = Array.Empty<double>();

        // Accelerometer [X, Y, Z]
        public double[] AccelerometerX { get; protected set; } = Array.Empty<double>();
        public double[] AccelerometerY { get; protected set; } = Array.Empty<double>();
        public double[] AccelerometerZ { get; protected set; } = Array.Empty<double>();

        // Magnetometer [X, Y, Z]
        public double[] MagnetometerX { get; protected set; } = Array.Empty<double>();
        public double[] MagnetometerY { get; protected set; } = Array.Empty<double>();
        public double[] MagnetometerZ { get; protected set; } = Array.Empty<double>();

        public string GyroscopeUnits    { get; protected set; } = "";
        public string AccelerometerUnits { get; protected set; } = "";
        public string MagnetometerUnits  { get; protected set; } = "";

        // -------------------------------------------------------------------------
        // _Import — exact port of Python _Import
        // data[:, 1-9] → Gyr XYZ, Acc XYZ, Mag XYZ
        // -------------------------------------------------------------------------
        protected void Import(string fileNamePrefix)
        {
            double[,] data = ImportCSVnumeric(fileNamePrefix);
            if (data.GetLength(0) == 0) return;

            int rows = data.GetLength(0);
            GyroscopeX    = new double[rows];
            GyroscopeY    = new double[rows];
            GyroscopeZ    = new double[rows];
            AccelerometerX = new double[rows];
            AccelerometerY = new double[rows];
            AccelerometerZ = new double[rows];
            MagnetometerX  = new double[rows];
            MagnetometerY  = new double[rows];
            MagnetometerZ  = new double[rows];

            for (int i = 0; i < rows; i++)
            {
                GyroscopeX[i]     = data[i, 1];
                GyroscopeY[i]     = data[i, 2];
                GyroscopeZ[i]     = data[i, 3];
                AccelerometerX[i] = data[i, 4];
                AccelerometerY[i] = data[i, 5];
                AccelerometerZ[i] = data[i, 6];
                MagnetometerX[i]  = data[i, 7];
                MagnetometerY[i]  = data[i, 8];
                MagnetometerZ[i]  = data[i, 9];
            }
        }
    }
}
