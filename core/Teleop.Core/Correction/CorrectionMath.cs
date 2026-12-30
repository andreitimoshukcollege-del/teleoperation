using System;
using Teleop.Core.Types;

// C# 9: block-scoped namespace only. File-scoped namespaces (namespace X;) are C# 10
// and will not compile in Unity 2022.3.
namespace Teleop.Core.Correction
{
    /// <summary>What every corrector of this folder shares: the check of its settings.</summary>
    internal static class CorrectionMath
    {
        /// <summary>Things are numbered with one byte, so a table with this many places holds them all.</summary>
        internal const int IdCount = 256;

        internal static void CheckConfig(in SceneCorrectorConfig config)
        {
            if (config.TicksPerSecond <= 0)
            {
                throw new ArgumentOutOfRangeException(nameof(config), config.TicksPerSecond, "TicksPerSecond must be positive.");
            }

            if (config.MaxThings <= 0 || config.MaxThings >= IdCount)
            {
                throw new ArgumentOutOfRangeException(nameof(config), config.MaxThings, "MaxThings must be 1 to 255.");
            }

            if (!(config.CommandDelaySeconds >= 0.0) || !(config.MarginSeconds >= 0.0))
            {
                throw new ArgumentOutOfRangeException(nameof(config), "The command delay and the margin must not be negative.");
            }

            if (!(Math.Abs(config.Up.Length() - 1f) < 1e-3f))
            {
                throw new ArgumentOutOfRangeException(nameof(config), "Up must be a unit vector.");
            }
        }
    }
}
