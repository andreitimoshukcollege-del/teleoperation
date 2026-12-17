using System;
using System.Collections.Generic;
using System.Text;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// What a scan's manifest says each part is: its <c>part_meta</c> entry's <c>kind</c> (<c>object</c>, <c>obstacle</c>,
    /// <c>support</c>, <c>floor</c>, <c>backdrop</c>, ...), keyed by the part's name. Core keeps the manifest as a string
    /// (<c>ReconScan.ManifestJson</c>) and the part table stays authoritative for geometry; this reads only the kinds.
    /// A scan from before <c>part_meta</c> (or a manifest this cannot read) has no kinds, and <see cref="KindOf"/> falls back
    /// to the old ids' prefixes (<c>object_N</c>, <c>obstacle_N</c>). Pure C#: safe on the loader's worker thread.
    /// </summary>
    public static class ReconPartMeta
    {
        public const string Object = "object";
        public const string Obstacle = "obstacle";

        /// <summary>The room around the bench (docs/recon-scan-format.md, "The room"): drawn as context, never clipped to the bench.</summary>
        public const string Backdrop = "backdrop";
        public const string Floor = "floor";

        /// <summary>
        /// Also room: what was measured between the bench volume and the backdrop (clutter, cables, chairs), each
        /// third-person camera with its tripod as a model fitted at its calibrated pose, and the table past the workspace box
        /// out to its measured edge. Names as the build writes them (2026-12-17, branch recon-midfield); a scan without
        /// them draws the room as backdrop and floor.
        /// </summary>
        public const string Surroundings = "surroundings";
        public const string Rig = "rig";
        public const string SupportExtension = "support_extension";

        /// <summary>A room part: the backdrop, the floor, the surroundings, a camera rig or the rest of the table.</summary>
        public static bool IsRoom(string kind) =>
            kind == Backdrop || kind == Floor || kind == Surroundings || kind == Rig || kind == SupportExtension;

        /// <summary>Each part name's <c>kind</c> from the manifest's <c>part_meta</c>; empty when there is none. Never throws.</summary>
        public static Dictionary<string, string> Kinds(string manifestJson)
        {
            var kinds = new Dictionary<string, string>(StringComparer.Ordinal);
            if (string.IsNullOrEmpty(manifestJson)) return kinds;
            try
            {
                int i = 0;
                Skip(manifestJson, ref i);
                if (i >= manifestJson.Length || manifestJson[i] != '{') return kinds;
                ForEachMember(manifestJson, ref i, (key, s, at) =>
                {
                    if (key != "part_meta") return SkipValue(s, at);
                    int j = at;
                    Skip(s, ref j);
                    if (j >= s.Length || s[j] != '{') return SkipValue(s, at);
                    ForEachMember(s, ref j, (part, s2, at2) =>
                    {
                        int k = at2;
                        Skip(s2, ref k);
                        if (k >= s2.Length || s2[k] != '{') return SkipValue(s2, at2);
                        ForEachMember(s2, ref k, (field, s3, at3) =>
                        {
                            int m = at3;
                            Skip(s3, ref m);
                            if (field == "kind" && m < s3.Length && s3[m] == '"')
                            {
                                kinds[part] = Text(s3, ref m);
                                return m;
                            }
                            return SkipValue(s3, at3);
                        });
                        return k;
                    });
                    return j;
                });
            }
            catch (Exception e) when (e is FormatException || e is IndexOutOfRangeException || e is ArgumentOutOfRangeException)
            {
                // A manifest this cannot read: kinds found so far stand, the rest fall back to the old prefixes.
            }
            return kinds;
        }

        /// <summary>
        /// The part's kind: its <c>part_meta</c> entry's, else (an older scan) <see cref="Object"/> or <see cref="Obstacle"/>
        /// from an <c>object_</c> or <c>obstacle_</c> name, <see cref="Backdrop"/> or <see cref="Floor"/> from a part named so,
        /// else "".
        /// </summary>
        public static string KindOf(string partName, IReadOnlyDictionary<string, string> kinds)
        {
            if (kinds != null && partName != null && kinds.TryGetValue(partName, out string kind)) return kind;
            if (partName == null) return "";
            if (partName.StartsWith("object_", StringComparison.OrdinalIgnoreCase)) return Object;
            if (partName.StartsWith("obstacle_", StringComparison.OrdinalIgnoreCase)) return Obstacle;
            if (string.Equals(partName, Backdrop, StringComparison.OrdinalIgnoreCase)) return Backdrop;
            if (string.Equals(partName, Floor, StringComparison.OrdinalIgnoreCase)) return Floor;
            if (string.Equals(partName, Surroundings, StringComparison.OrdinalIgnoreCase)) return Surroundings;
            return "";
        }

        // --- the smallest JSON walk that finds part_meta: members of an object, any value skipped whole ---

        private delegate int Member(string key, string s, int valueAt);

        /// <summary>Walks the object at <paramref name="i"/> ('{'); <paramref name="member"/> returns the index after the value.</summary>
        private static void ForEachMember(string s, ref int i, Member member)
        {
            i++; // '{'
            Skip(s, ref i);
            if (s[i] == '}') { i++; return; }
            while (true)
            {
                Skip(s, ref i);
                string key = Text(s, ref i);
                Skip(s, ref i);
                if (s[i++] != ':') throw new FormatException("':' expected");
                i = member(key, s, i);
                Skip(s, ref i);
                if (s[i] == ',') { i++; continue; }
                if (s[i] == '}') { i++; return; }
                throw new FormatException("',' or '}' expected");
            }
        }

        private static int SkipValue(string s, int i)
        {
            Skip(s, ref i);
            char c = s[i];
            if (c == '"') { Text(s, ref i); return i; }
            if (c == '{' || c == '[')
            {
                int depth = 0;
                while (true)
                {
                    char d = s[i];
                    if (d == '"') { Text(s, ref i); continue; }
                    i++;
                    if (d == '{' || d == '[') depth++;
                    else if ((d == '}' || d == ']') && --depth == 0) return i;
                }
            }
            int start = i;
            while (i < s.Length && s[i] != ',' && s[i] != '}' && s[i] != ']' && !char.IsWhiteSpace(s[i])) i++;
            if (i == start) throw new FormatException("a value expected");
            return i;
        }

        private static void Skip(string s, ref int i)
        {
            while (i < s.Length && char.IsWhiteSpace(s[i])) i++;
        }

        private static string Text(string s, ref int i)
        {
            if (s[i] != '"') throw new FormatException("a string expected");
            i++;
            var sb = new StringBuilder();
            while (s[i] != '"')
            {
                char c = s[i++];
                if (c != '\\') { sb.Append(c); continue; }
                char e = s[i++];
                switch (e)
                {
                    case 'n': sb.Append('\n'); break;
                    case 't': sb.Append('\t'); break;
                    case 'r': sb.Append('\r'); break;
                    case 'b': sb.Append('\b'); break;
                    case 'f': sb.Append('\f'); break;
                    case 'u': sb.Append((char)Convert.ToInt32(s.Substring(i, 4), 16)); i += 4; break;
                    default: sb.Append(e); break;
                }
            }
            i++;
            return sb.ToString();
        }
    }
}
