using System;
using System.IO;
using System.Globalization;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    /// <summary>
    /// Port of DataBaseClass.py — base for all xIMU data classes.
    /// Handles CSV file import, packet numbering, figure name generation.
    /// </summary>
    public abstract class DataBaseClass
    {
        public string FileNameAppendage { get; protected set; } = "";
        public int NumPackets { get; protected set; } = 0;
        public double[] PacketNumber { get; protected set; } = Array.Empty<double>();

        // -------------------------------------------------------------------------
        // _ImportCSVnumeric — mirrors Python _ImportCSVnumeric
        // -------------------------------------------------------------------------
        protected double[,] ImportCSVnumeric(string fileNamePrefix)
        {
            string fileName = CreateFileName(fileNamePrefix);
            var lines = File.ReadAllLines(fileName);

            // Skip header (row 0)
            int dataRows = lines.Length - 1;
            if (dataRows <= 0)
                throw new Exception("File contains no data rows.");

            // First pass: determine column count
            string[] firstCols = lines[1].Split(',');
            int cols = firstCols.Length;

            double[,] data = new double[dataRows, cols];
            for (int r = 0; r < dataRows; r++)
            {
                string[] parts = lines[r + 1].Split(',');
                for (int c = 0; c < cols && c < parts.Length; c++)
                {
                    if (double.TryParse(parts[c].Trim(), NumberStyles.Any,
                                        CultureInfo.InvariantCulture, out double val))
                        data[r, c] = val;
                    else
                        data[r, c] = double.NaN;
                }
            }

            // PacketNumber = data[:, 0]
            PacketNumber = new double[dataRows];
            for (int r = 0; r < dataRows; r++)
                PacketNumber[r] = data[r, 0];
            NumPackets = dataRows;

            return data;
        }

        // -------------------------------------------------------------------------
        // _ImportCSVmixed — mirrors Python _ImportCSVmixed (returns string[][])
        // -------------------------------------------------------------------------
        protected string[][] ImportCSVmixed(string fileNamePrefix)
        {
            string fileName = CreateFileName(fileNamePrefix);
            var lines = File.ReadAllLines(fileName);

            // Skip header
            int dataRows = lines.Length - 1;
            if (dataRows <= 0) return Array.Empty<string[]>();

            string[][] columns = Array.Empty<string[]>();
            // Determine col count from first data line
            string[] firstRow = lines[1].Split(',');
            int cols = firstRow.Length;

            columns = new string[cols][];
            for (int c = 0; c < cols; c++)
                columns[c] = new string[dataRows];

            for (int r = 0; r < dataRows; r++)
            {
                string[] parts = lines[r + 1].Split(',');
                for (int c = 0; c < cols && c < parts.Length; c++)
                    columns[c][r] = parts[c].Trim();
            }

            // PacketNumber from column 0
            PacketNumber = new double[dataRows];
            for (int r = 0; r < dataRows; r++)
            {
                if (double.TryParse(columns[0][r], NumberStyles.Any,
                                    CultureInfo.InvariantCulture, out double v))
                    PacketNumber[r] = v;
            }
            NumPackets = dataRows;

            return columns;
        }

        // -------------------------------------------------------------------------
        // _CreateFigName — mirrors Python _CreateFigName
        // -------------------------------------------------------------------------
        protected string CreateFigName()
        {
            string nameExt = Path.GetFileName(FileNameAppendage);
            string name = Path.GetFileNameWithoutExtension(nameExt);
            // Python: name[1:]  → remove leading '_'
            return name.Length > 1 ? name.Substring(1) : name;
        }

        // -------------------------------------------------------------------------
        // _CreateFileName — mirrors Python _CreateFileName
        // -------------------------------------------------------------------------
        protected string CreateFileName(string fileNamePrefix)
        {
            string fileName = fileNamePrefix + FileNameAppendage;
            if (!File.Exists(fileName))
                throw new FileNotFoundException($"File not found. No data was imported: {fileName}");
            return fileName;
        }
    }
}
