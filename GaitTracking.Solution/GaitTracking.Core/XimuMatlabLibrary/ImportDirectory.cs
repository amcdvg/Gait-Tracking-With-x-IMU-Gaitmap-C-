using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;

namespace GaitTracking.Core.XimuMatlabLibrary
{
    public static class ImportDirectoryModule
    {
        public static Dictionary<string, XIMUdataClass> ImportDirectory(string directory)
        {
            var searchPattern = "*_*.csv";
            var listing = Directory.GetFiles(directory, searchPattern);
            
            var fileNamePrefixes = new List<string>();
            foreach (var f in listing)
            {
                var basename = Path.GetFileName(f);
                var prefix = basename.Split('_')[0];
                if (!fileNamePrefixes.Contains(prefix))
                {
                    fileNamePrefixes.Add(prefix);
                }
            }
            
            var xIMUdataObjs = new List<XIMUdataClass>();
            
            foreach (var prefix in fileNamePrefixes)
            {
                try
                {
                    var fullPrefix = Path.Combine(directory, prefix);
                    var obj = new XIMUdataClass(fullPrefix);
                    xIMUdataObjs.Add(obj);
                }
                catch
                {
                    // Pass
                }
            }
            
            if (xIMUdataObjs.Count == 0)
                throw new Exception("No data was imported.");
                
            var xIMUdataStruct = new Dictionary<string, XIMUdataClass>();
            
            try
            {
                foreach (var obj in xIMUdataObjs)
                {
                    if (obj.RegisterData != null)
                    {
                        int deviceIdDec = (int)obj.RegisterData.GetValueAtAddress(2);
                        string fieldName = "ID_" + deviceIdDec.ToString("X");
                        xIMUdataStruct[fieldName] = obj;
                    }
                    else
                    {
                        throw new Exception("RegisterData not available");
                    }
                }
            }
            catch
            {
                xIMUdataStruct.Clear();
                for (int i = 0; i < xIMUdataObjs.Count; i++)
                {
                    var prefix = fileNamePrefixes[i];
                    var alphanumPrefix = new string(prefix.Where(char.IsLetterOrDigit).ToArray());
                    var fieldName = "FILE_" + alphanumPrefix;
                    xIMUdataStruct[fieldName] = xIMUdataObjs[i];
                }
            }
            
            var sortedDict = xIMUdataStruct.OrderBy(kvp => kvp.Key).ToDictionary(kvp => kvp.Key, kvp => kvp.Value);
            return sortedDict;
        }
    }
}
