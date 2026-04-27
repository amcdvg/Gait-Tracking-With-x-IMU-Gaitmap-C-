using System;
using System.Globalization;
using System.Linq;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public class RegisterDataClass : DataBaseClass
    {
        public double[] Address { get; private set; } = Array.Empty<double>();
        public double[] Value { get; private set; } = Array.Empty<double>();
        public double[] FloatValue { get; private set; } = Array.Empty<double>();
        public string[] Name { get; private set; } = Array.Empty<string>();

        public RegisterDataClass(string fileNamePrefix)
        {
            FileNameAppendage = "_Registers.csv";

            var data = ImportCSVmixed(fileNamePrefix);
            if (data.Length >= 5)
            {
                Address = ParseDoubleArray(data[1]);
                Value = ParseDoubleArray(data[2]);
                FloatValue = ParseDoubleArray(data[3]);
                Name = data[4];
            }
        }

        private double[] ParseDoubleArray(string[] input)
        {
            var result = new double[input.Length];
            for (int i = 0; i < input.Length; i++)
            {
                if (double.TryParse(input[i], NumberStyles.Any, CultureInfo.InvariantCulture, out double val))
                    result[i] = val;
            }
            return result;
        }

        public double GetValueAtAddress(double address) => ValueAtIndexes(IndexesOfAddress(address));
        public double GetFloatValueAtAddress(double address) => FloatValueAtIndexes(IndexesOfAddress(address));
        public double GetValueAtName(string name) => ValueAtIndexes(IndexesOfName(name));
        public double GetFloatValueAtName(string name) => FloatValueAtIndexes(IndexesOfName(name));

        private int[] IndexesOfAddress(double address)
        {
            var indexes = Enumerable.Range(0, Address.Length).Where(i => Address[i] == address).ToArray();
            if (indexes.Length == 0) throw new Exception("Register address not found.");
            return indexes;
        }

        private int[] IndexesOfName(string name)
        {
            var indexes = Enumerable.Range(0, Name.Length).Where(i => Name[i] == name).ToArray();
            if (indexes.Length == 0) throw new Exception("Register name not found.");
            return indexes;
        }

        private double ValueAtIndexes(int[] indexes)
        {
            var uniqueVals = indexes.Select(i => Value[i]).Distinct().ToArray();
            if (uniqueVals.Length > 1) throw new Exception("Conflicting register values exist.");
            return uniqueVals[0];
        }

        private double FloatValueAtIndexes(int[] indexes)
        {
            var uniqueVals = indexes.Select(i => FloatValue[i]).Distinct().ToArray();
            if (uniqueVals.Length > 1) throw new Exception("Conflicting register values exist.");
            return uniqueVals[0];
        }
    }
}
