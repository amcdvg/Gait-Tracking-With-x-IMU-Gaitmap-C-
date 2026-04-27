// Program.cs — Entry point for GaitTracking.App
namespace GaitTracking.App
{
    class Program
    {
        static void Main(string[] args)
        {
            // -------------------------------------------------------------------------
            // Select dataset — mirrors Python line 20:
            //   filePath = '/Users/amc/Documents/Gaitmap3/datasets/...'
            // Pass as first argument: dotnet run -- path/to/dataset.txt
            // Or --no-animation flag: dotnet run -- --no-animation path/to/dataset.txt
            // Available datasets:
            //   carrera_5m_100hz_20260406_185459_tem2.txt       (correr, 100Hz)
            //   caminata_5metros_20260406_185421_tem2.txt        (marcha, 100Hz)
            //   salto_horizontal_40cm_100hz_20260219_184559_tem2.txt (salto, 100Hz)
            //   Carrera2_5metros_100hz_20260406_185535_tem2.txt  (correr, 100Hz)
            // -------------------------------------------------------------------------
            bool noAnimation = false;
            string? filePath = null;

            foreach (var arg in args)
            {
                if (arg == "--no-animation")
                    noAnimation = true;
                else if (!arg.StartsWith("--"))
                    filePath = arg;
            }

            // Default dataset (mirrors Python line 20 — change here to match Python)
            if (filePath == null)
                filePath = "/Users/amc/Documents/Gaitmap3/datasets/caminata_5metros_20260406_185421_tem2.txt";

            Console.WriteLine("=== GaitTracking.App — ScriptTwoSensors (dos sensores) ===");
            ScriptTwoSensors.Run(filePath, noAnimation);
        }
    }
}
