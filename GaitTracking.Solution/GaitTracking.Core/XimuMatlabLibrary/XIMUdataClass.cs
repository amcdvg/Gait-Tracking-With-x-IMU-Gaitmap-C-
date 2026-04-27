using System;
using System.IO;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    /// <summary>
    /// Port of xIMUdataClass.py — top-level container that loads all sub-data classes.
    /// Mirrors exact try/catch loading logic, SampleRate argument dispatching.
    /// </summary>
    public class XIMUdataClass
    {
        public string FileNamePrefix { get; }

        // All data containers — null if file not found (mirrors Python None)
        public CalInertialAndMagneticDataClass? CalInertialAndMagneticData { get; private set; }
        public RawInertialAndMagneticDataClass? RawInertialAndMagneticData { get; private set; }
        // Additional data classes (stubs; add full impl only if script uses them)
        // These are preserved as null when their CSV files don't exist — same as Python
        public ErrorDataClass? ErrorData { get; private set; }
        public CommandDataClass? CommandData { get; private set; }
        public RegisterDataClass? RegisterData { get; private set; }
        public DateTimeDataClass? DateTimeData { get; private set; }
        public RawBatteryAndThermometerDataClass? RawBatteryAndThermometerData { get; private set; }
        public CalBatteryAndThermometerDataClass? CalBatteryAndThermometerData { get; private set; }
        public QuaternionDataClass? QuaternionData { get; private set; }
        public RotationMatrixDataClass? RotationMatrixData { get; private set; }
        public EulerAnglesDataClass? EulerAnglesData { get; private set; }
        public DigitalIODataClass? DigitalIOdata { get; private set; }
        public RawAnalogueInputDataClass? RawAnalogueInputData { get; private set; }
        public CalAnalogueInputDataClass? CalAnalogueInputData { get; private set; }
        public PWMoutputDataClass? PWMoutputData { get; private set; }
        public RawADXL345busDataClass? RawADXL345busData { get; private set; }
        public CalADXL345busDataClass? CalADXL345busData { get; private set; }

        // -------------------------------------------------------------------------
        // Constructor — mirrors Python __init__(*args, **kwargs)
        // Usage: new XIMUdataClass(filePath)
        //        new XIMUdataClass(filePath, "InertialMagneticSampleRate", 256.0)
        // -------------------------------------------------------------------------
        public XIMUdataClass(string fileNamePrefix, string? optKey = null, double optVal = 0.0)
        {
            FileNamePrefix = fileNamePrefix;
            bool dataImported = false;

            // --- Try to load each data type — silently skip if file not found ---
            try { ErrorData = new ErrorDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { CommandData = new CommandDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { RegisterData = new RegisterDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { DateTimeData = new DateTimeDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { RawBatteryAndThermometerData = new RawBatteryAndThermometerDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { CalBatteryAndThermometerData = new CalBatteryAndThermometerDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { RawInertialAndMagneticData = new RawInertialAndMagneticDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { CalInertialAndMagneticData = new CalInertialAndMagneticDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { QuaternionData = new QuaternionDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { EulerAnglesData = new EulerAnglesDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { RotationMatrixData = new RotationMatrixDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { DigitalIOdata = new DigitalIODataClass(fileNamePrefix); dataImported = true; } catch { }
            try { RawAnalogueInputData = new RawAnalogueInputDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { CalAnalogueInputData = new CalAnalogueInputDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { PWMoutputData = new PWMoutputDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { RawADXL345busData = new RawADXL345busDataClass(fileNamePrefix); dataImported = true; } catch { }
            try { CalADXL345busData = new CalADXL345busDataClass(fileNamePrefix); dataImported = true; } catch { }

            if (!dataImported)
                throw new Exception("No data was imported.");

            // --- Apply optional SampleRate argument ---
            if (optKey != null && optVal != 0.0)
            {
                switch (optKey)
                {
                    case "InertialMagneticSampleRate":
                        if (RawInertialAndMagneticData != null)
                            RawInertialAndMagneticData.SampleRate = optVal;
                        if (CalInertialAndMagneticData != null)
                            CalInertialAndMagneticData.SampleRate = optVal;
                        break;

                    case "DateTimeSampleRate":
                    case "BattThermSampleRate":
                    case "QuaternionSampleRate":
                    case "DigitalIOSampleRate":
                    case "AnalogueInputSampleRate":
                    case "ADXL345SampleRate":
                        // No concrete data class loaded for these — matches Python try/except pass
                        break;

                    default:
                        throw new ArgumentException($"Invalid argument: {optKey}");
                }
            }
        }

        // -------------------------------------------------------------------------
        // _SampleRateFromRegValue — mirrors Python floor(2^(value-1))
        // -------------------------------------------------------------------------
        public static int SampleRateFromRegValue(int value)
        {
            return (int)Math.Floor(Math.Pow(2, value - 1));
        }
    }
}
