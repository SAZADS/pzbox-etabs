// PZ Box plugin for ETABS.
//
// Tools > PZ Box starts the PZ Box window (Python) and hands it the ETABS
// process id, so the window attaches to this ETABS. The plugin then returns
// control to ETABS at once: the window is a separate program and ETABS stays
// usable while it is open.
//
// Build:     build_plugin.bat          (needs only the .NET Framework 4.x compiler)
// Configure: python -m pzbox --write-plugin-config
// Add:       ETABS > Tools > Add/Show Plugins > Browse > PZBoxPlugin.dll > Add
//
// Written for C# 5 so the compiler that ships with Windows can build it.

using System;
using System.Diagnostics;
using System.IO;
using System.Reflection;
using System.Windows.Forms;
using ETABSv1;

namespace PZBoxPlugin
{
    public class cPlugin : cPluginContract
    {
        const string Version = "1.0.0";
        const string Title = "PZ Box";

        public int Info(ref string Text)
        {
            Text = "PZ Box " + Version + ": explicit panel-zone boxes for steel frame joints.\r\n" +
                   "Opens the PZ Box window, which previews the boxes and builds them on a copy of the model.\r\n" +
                   "Needs Python 3.8 or later with comtypes. Author: Sina Azad. MIT licence.";
            return 0;
        }

        public void Main(ref cSapModel SapModel, ref cPluginCallback ISapPlugin)
        {
            int flag = 1;
            try
            {
                flag = Launch();
            }
            catch (Exception ex)
            {
                Warn("PZ Box could not start:\r\n\r\n" + ex.Message);
            }
            finally
            {
                // ETABS waits until Finish is called, so it is called on every path.
                ISapPlugin.Finish(flag);
            }
        }

        static int Launch()
        {
            string pluginDir = Path.GetDirectoryName(Assembly.GetExecutingAssembly().Location);
            string python = null;
            string packageDir = null;

            string ini = Path.Combine(pluginDir, "PZBoxPlugin.ini");
            if (File.Exists(ini))
            {
                foreach (string raw in File.ReadAllLines(ini))
                {
                    string line = raw.Trim();
                    int eq = line.IndexOf('=');
                    if (eq <= 0 || line.StartsWith(";") || line.StartsWith("#"))
                        continue;
                    string key = line.Substring(0, eq).Trim().ToLowerInvariant();
                    string value = line.Substring(eq + 1).Trim().Trim('"');
                    if (key == "python") python = value;
                    else if (key == "package_dir") packageDir = value;
                }
            }
            if (string.IsNullOrEmpty(packageDir))
                packageDir = Path.GetDirectoryName(pluginDir);
            if (string.IsNullOrEmpty(python))
                python = "pythonw.exe";

            if (!Directory.Exists(Path.Combine(packageDir, "pzbox")))
            {
                Warn("The pzbox folder was not found in\r\n" + packageDir + "\r\n\r\n" +
                     "Run this once in a command window, in the PZ Box folder:\r\n" +
                     "    python -m pzbox --write-plugin-config");
                return 1;
            }

            ProcessStartInfo start = new ProcessStartInfo(python,
                "-m pzbox --pid " + Process.GetCurrentProcess().Id);
            start.WorkingDirectory = packageDir;
            start.UseShellExecute = false;
            start.EnvironmentVariables["PYTHONPATH"] = packageDir;

            Process window = Process.Start(start);
            // A Python that stops within two seconds did not open the window.
            if (window.WaitForExit(2000) && window.ExitCode != 0)
            {
                Warn("Python stopped at once (exit code " + window.ExitCode + ").\r\n\r\n" +
                     "To see why, run in a command window:\r\n" +
                     "    cd /d \"" + packageDir + "\"\r\n" +
                     "    python -m pzbox");
                return 1;
            }
            return 0;
        }

        static void Warn(string text)
        {
            MessageBox.Show(text, Title, MessageBoxButtons.OK, MessageBoxIcon.Warning);
        }
    }
}
