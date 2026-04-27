using System;
using System.Collections.Generic;
using System.Linq;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public static class SyncroniseDataModule
    {
        public static void SyncroniseData(Dictionary<string, XIMUdataClass> xIMUdata, bool useAX0fallingEdge = false, double[] startEventTimes = null, double[] endEventTimes = null)
        {
            var xIMUdataObjs = xIMUdata.Values.ToList();
            var startTimes = startEventTimes != null ? new List<double>(startEventTimes) : new List<double>();
            var endTimes = endEventTimes != null ? new List<double>(endEventTimes) : new List<double>();

            if (useAX0fallingEdge)
            {
                foreach (var obj in xIMUdataObjs)
                {
                    if (obj.DigitalIOdata != null)
                    {
                        var ax0State = obj.DigitalIOdata.State["AX0"];
                        var diffState = new double[ax0State.Length];
                        diffState[0] = 0;
                        for (int i = 1; i < ax0State.Length; i++)
                            diffState[i] = ax0State[i] - ax0State[i - 1];

                        var fallingEdgeTimes = new List<double>();
                        for (int i = 0; i < diffState.Length; i++)
                        {
                            if (diffState[i] == -1 || (i == 0 && ax0State[0] == -1))
                            {
                                fallingEdgeTimes.Add(obj.DigitalIOdata.Time[i]);
                            }
                        }

                        if (fallingEdgeTimes.Count > 0)
                            startTimes.Add(fallingEdgeTimes[0]);
                        if (fallingEdgeTimes.Count > 1)
                            endTimes.Add(fallingEdgeTimes[fallingEdgeTimes.Count - 1]);
                    }
                }
            }

            if (startTimes.Count != xIMUdataObjs.Count)
                throw new Exception("Length of StartEventTimes vector must equal number of xIMUdataClass objects");

            for (int i = 0; i < xIMUdataObjs.Count; i++)
            {
                var obj = xIMUdataObjs[i];
                var t = -startTimes[i];

                if (obj.DateTimeData != null) obj.DateTimeData.StartTime = t;
                if (obj.RawBatteryAndThermometerData != null) obj.RawBatteryAndThermometerData.StartTime = t;
                if (obj.CalBatteryAndThermometerData != null) obj.CalBatteryAndThermometerData.StartTime = t;
                if (obj.RawInertialAndMagneticData != null) obj.RawInertialAndMagneticData.StartTime = t;
                if (obj.CalInertialAndMagneticData != null) obj.CalInertialAndMagneticData.StartTime = t;
                if (obj.QuaternionData != null) obj.QuaternionData.StartTime = t;
                if (obj.RotationMatrixData != null) obj.RotationMatrixData.StartTime = t;
                if (obj.EulerAnglesData != null) obj.EulerAnglesData.StartTime = t;
                if (obj.DigitalIOdata != null) obj.DigitalIOdata.StartTime = t;
                if (obj.RawAnalogueInputData != null) obj.RawAnalogueInputData.StartTime = t;
                if (obj.CalAnalogueInputData != null) obj.CalAnalogueInputData.StartTime = t;
                if (obj.RawADXL345busData != null) obj.RawADXL345busData.StartTime = t;
                if (obj.CalADXL345busData != null) obj.CalADXL345busData.StartTime = t;
            }

            if (endTimes.Count == 0) return;

            if (endTimes.Count != xIMUdataObjs.Count)
                throw new Exception("Length of EndEventTimes vector must equal number of xIMUdataClass objects");

            double baseDiff = endTimes[0] - startTimes[0];
            var scalers = new double[endTimes.Count];
            for (int i = 0; i < endTimes.Count; i++)
                scalers[i] = (endTimes[i] - startTimes[i]) / baseDiff;

            for (int i = 1; i < xIMUdataObjs.Count; i++)
            {
                var obj = xIMUdataObjs[i];
                var s = scalers[i];
                var t = startTimes[i];

                void Scale(TimeSeriesDataBaseClass h)
                {
                    if (h != null)
                    {
                        h.SampleRate = s * h.SampleRate;
                        h.StartTime = t / s;
                    }
                }

                Scale(obj.DateTimeData);
                Scale(obj.RawBatteryAndThermometerData);
                Scale(obj.CalBatteryAndThermometerData);
                Scale(obj.RawInertialAndMagneticData);
                Scale(obj.CalInertialAndMagneticData);
                Scale(obj.QuaternionData);
                Scale(obj.RotationMatrixData);
                Scale(obj.EulerAnglesData);
                Scale(obj.DigitalIOdata);
                Scale(obj.RawAnalogueInputData);
                Scale(obj.CalAnalogueInputData);
                Scale(obj.RawADXL345busData);
                Scale(obj.CalADXL345busData);
            }
        }
    }
}
