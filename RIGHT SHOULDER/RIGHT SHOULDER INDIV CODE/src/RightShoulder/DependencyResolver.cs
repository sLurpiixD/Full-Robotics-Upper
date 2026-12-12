using System;
using System.Collections.Generic;
using System.IO;
using System.Reflection;

namespace robotics_control
{
    /// <summary>
    /// Resolves the two Kinect managed assemblies from the deployed package
    /// first, then from a local SDK installation. Nothing here touches a
    /// Microsoft.Kinect type, so a machine without the SDK can still run the
    /// startup compatibility check.
    /// </summary>
    internal static class DependencyResolver
    {
        private const string KinectAssembly = "Microsoft.Kinect";
        private const string FaceAssembly = "Microsoft.Kinect.Face";

        private static bool _installed;

        internal static void Install()
        {
            if (_installed)
                return;
            _installed = true;
            AppDomain.CurrentDomain.AssemblyResolve += Resolve;
        }

        /// <summary>True when the core Kinect managed assembly exists anywhere.</summary>
        internal static bool IsKinectAvailable()
        {
            return Find(KinectAssembly).Path != null;
        }

        /// <summary>Short line for the Kinect Config info panel.</summary>
        internal static string Describe()
        {
            Candidate found = Find(KinectAssembly);
            if (found.Path == null)
                return "Kinect assembly: not found";
            return "Kinect assembly: " + found.Source;
        }

        private static Assembly Resolve(object sender, ResolveEventArgs args)
        {
            string name;
            try { name = new AssemblyName(args.Name).Name; }
            catch (Exception) { return null; }

            if (string.Equals(name, KinectAssembly, StringComparison.Ordinal) ||
                string.Equals(name, FaceAssembly, StringComparison.Ordinal))
            {
                Candidate found = Find(name);
                if (found.Path == null)
                    return null;

                Assembly assembly = Assembly.LoadFrom(found.Path);
                Program.LogMessage("Kinect assembly " + name + " loaded from " +
                                   found.Source + ": " + found.Path);
                return assembly;
            }

            // The placeholder EXE shares the managed Emgu assemblies from the
            // parent folder. This replaces the old placeholder-only handler.
            string parent = Path.GetFullPath(
                Path.Combine(AppDomain.CurrentDomain.BaseDirectory, ".."));
            string shared = Path.Combine(parent, name + ".dll");
            if (!File.Exists(shared))
                return null;

            Assembly sharedAssembly = Assembly.LoadFrom(shared);
            Program.LogMessage("Shared assembly " + name + " loaded from " + shared);
            return sharedAssembly;
        }

        private static Candidate Find(string simpleName)
        {
            string fileName = simpleName + ".dll";
            foreach (string directory in CandidateDirectories())
            {
                string candidate = Path.Combine(directory, fileName);
                if (File.Exists(candidate))
                    return new Candidate(candidate, LabelFor(directory));
            }
            return new Candidate(null, "not found");
        }

        private static IEnumerable<string> CandidateDirectories()
        {
            string appDirectory = AppDomain.CurrentDomain.BaseDirectory;
            yield return appDirectory;

            string parent = Path.GetFullPath(Path.Combine(appDirectory, ".."));
            if (!string.Equals(parent, appDirectory, StringComparison.OrdinalIgnoreCase))
                yield return parent;

            string programFiles = Environment.GetEnvironmentVariable("ProgramFiles");
            if (!string.IsNullOrEmpty(programFiles))
                yield return Path.Combine(programFiles, "Microsoft SDKs", "Kinect", "v2.0_1409", "Assemblies");

            string programFilesX86 = Environment.GetEnvironmentVariable("ProgramFiles(x86)");
            if (!string.IsNullOrEmpty(programFilesX86))
            {
                yield return Path.Combine(programFilesX86, "Microsoft SDKs", "Kinect", "v2.0_1409", "Assemblies");
                yield return Path.Combine(
                    programFilesX86, "Microsoft SDKs", "Windows", "v8.0", "ExtensionSDKs",
                    "Microsoft.Kinect.Face", "2.0", "References", "CommonConfiguration", "neutral");
            }
        }

        private static string LabelFor(string directory)
        {
            string appDirectory = AppDomain.CurrentDomain.BaseDirectory;
            if (string.Equals(directory, appDirectory, StringComparison.OrdinalIgnoreCase))
                return "package";
            string parent = Path.GetFullPath(Path.Combine(appDirectory, ".."));
            if (string.Equals(directory, parent, StringComparison.OrdinalIgnoreCase))
                return "shared package";
            return "system SDK";
        }

        private struct Candidate
        {
            internal readonly string Path;
            internal readonly string Source;

            internal Candidate(string path, string source)
            {
                Path = path;
                Source = source;
            }
        }
    }
}
