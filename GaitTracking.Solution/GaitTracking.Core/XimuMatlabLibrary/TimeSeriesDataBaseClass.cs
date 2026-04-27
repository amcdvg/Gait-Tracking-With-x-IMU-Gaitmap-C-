using System;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    /// <summary>
    /// Port of TimeSeriesDataBaseClass.py.
    /// Maintains SampleRate, SamplePeriod, Time vector, StartTime — exact property/setter logic.
    /// </summary>
    public abstract class TimeSeriesDataBaseClass : DataBaseClass
    {
        private double[] _time = Array.Empty<double>();
        private double _sampleRate = 0.0;
        private double _startTime = 0.0;

        public string TimeAxis { get; protected set; } = "";

        // ---- Time property (read-only) ----
        public double[] Time => _time;

        // ---- SamplePeriod (read-only) ----
        public double SamplePeriod => _sampleRate == 0.0 ? 0.0 : 1.0 / _sampleRate;

        // ---- SampleRate with setter side-effects (mirrors Python @SampleRate.setter) ----
        public double SampleRate
        {
            get => _sampleRate;
            set
            {
                _sampleRate = value;
                if (_sampleRate == 0.0)
                {
                    _time = Array.Empty<double>();
                    TimeAxis = "Sample";
                }
                else if (NumPackets != 0)
                {
                    // np.arange(0, NumPackets) * (1/SampleRate) + StartTime
                    _time = new double[NumPackets];
                    double period = 1.0 / _sampleRate;
                    for (int i = 0; i < NumPackets; i++)
                        _time[i] = i * period + _startTime;
                    TimeAxis = "Time (s)";
                }
            }
        }

        // ---- StartTime with setter side-effects (mirrors Python @StartTime.setter) ----
        public double StartTime
        {
            get => _startTime;
            set
            {
                _startTime = value;
                // Trigger SampleRate setter logic
                SampleRate = _sampleRate;
            }
        }

        // Abstract Plot — overridden in subclasses
        public virtual void Plot() { }
    }
}
