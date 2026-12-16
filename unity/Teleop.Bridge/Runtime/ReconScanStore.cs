using System;
using System.IO;
using System.Security.Cryptography;
using System.Text;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// The app's scan folder, <c>Application.persistentDataPath/recon/</c> (docs/recon-scan-delivery.md section 4,
    /// "Writing"): <c>current.tscan</c>, which <see cref="ReconSceneBridge"/> polls, and <c>current.sha256</c> beside it,
    /// the hex sha256 of the file, so a scan already here (pushed over USB by <c>just push-galaxy-scene</c>, or fetched
    /// before) is recognised and not fetched again. Plain file I/O: call it off the main thread for big files.
    /// </summary>
    public static class ReconScanStore
    {
        public const string Sha256FileName = "current.sha256";

        /// <summary>
        /// Writes a verified scan where the loader finds it: <c>current.tscan.tmp</c>, then renamed over
        /// <c>current.tscan</c>, so the loader never reads half a file; then the sidecar the same way.
        /// </summary>
        public static void Install(string folder, byte[] data, string sha256Hex)
        {
            Directory.CreateDirectory(folder);
            string scan = Path.Combine(folder, ReconSceneBridge.FileName);
            ReplaceWith(scan, data);
            ReplaceWith(Path.Combine(folder, Sha256FileName), Encoding.ASCII.GetBytes(sha256Hex.ToLowerInvariant() + "\n"));
        }

        /// <summary>
        /// The hex sha256 of the scan in <paramref name="folder"/>, "" without one: from the sidecar when it is newer than
        /// the scan, otherwise hashed now (once; the sidecar is then written).
        /// </summary>
        public static string CurrentSha256(string folder)
        {
            string scan = Path.Combine(folder, ReconSceneBridge.FileName);
            string sidecar = Path.Combine(folder, Sha256FileName);
            if (!File.Exists(scan)) return "";
            if (File.Exists(sidecar) && File.GetLastWriteTimeUtc(sidecar) >= File.GetLastWriteTimeUtc(scan))
            {
                string text = File.ReadAllText(sidecar).Trim();
                if (text.Length == 64) return text.ToLowerInvariant();
            }

            string hex = Sha256Hex(File.ReadAllBytes(scan));
            ReplaceWith(sidecar, Encoding.ASCII.GetBytes(hex + "\n"));
            return hex;
        }

        public static string Sha256Hex(byte[] data)
        {
            using SHA256 sha = SHA256.Create();
            byte[] hash = sha.ComputeHash(data);
            var hex = new StringBuilder(hash.Length * 2);
            foreach (byte b in hash) hex.Append(b.ToString("x2"));
            return hex.ToString();
        }

        /// <summary><paramref name="path"/>.tmp written whole, then renamed over <paramref name="path"/>.</summary>
        private static void ReplaceWith(string path, byte[] data)
        {
            string tmp = path + ".tmp";
            File.WriteAllBytes(tmp, data);
            if (File.Exists(path)) File.Replace(tmp, path, null);
            else File.Move(tmp, path);
        }
    }
}
