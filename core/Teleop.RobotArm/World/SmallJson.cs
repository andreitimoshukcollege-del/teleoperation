using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.World
{
    /// <summary>
    /// JSON text as plain objects: a <c>Dictionary&lt;string, object?&gt;</c>, a <c>List&lt;object?&gt;</c>, a string, a double, a bool or null. For the
    /// scan's manifest only (<see cref="ScanReach"/>): this library has no packages, and Unity's own reader can't read lists of lists.
    /// </summary>
    internal sealed class SmallJson
    {
        private const int DeepestNesting = 64;
        private readonly string _s;
        private int _i, _depth;

        private SmallJson(string s) => _s = s;

        /// <exception cref="FormatException">The text is not JSON.</exception>
        public static object? Parse(string text)
        {
            var p = new SmallJson(text);
            object? value = p.Value();
            p.Space();
            return p._i == text.Length ? value : throw p.Wrong();
        }

        private FormatException Wrong() => new FormatException($"not JSON at character {_i}");

        private char Next()
        {
            Space();
            return _i < _s.Length ? _s[_i] : throw Wrong();
        }

        private void Space()
        {
            while (_i < _s.Length && char.IsWhiteSpace(_s[_i])) _i++;
        }

        private bool Take(char c)
        {
            if (Next() != c) return false;
            _i++;
            return true;
        }

        private object? Value()
        {
            char c = Next();
            if (c == '"') return Text();
            if (c == '{' || c == '[')
            {
                if (++_depth > DeepestNesting) throw Wrong();
                _i++;
                object? all = c == '{' ? Members() : (object)Items();
                _depth--;
                return all;
            }

            int from = _i;
            while (_i < _s.Length && ",]}".IndexOf(_s[_i]) < 0 && !char.IsWhiteSpace(_s[_i])) _i++;
            string word = _s.Substring(from, _i - from);
            if (word == "null") return null;
            if (word == "true" || word == "false") return word == "true";
            if (word == "NaN") return double.NaN; // Python writes these three as words
            if (word == "Infinity") return double.PositiveInfinity;
            if (word == "-Infinity") return double.NegativeInfinity;
            return double.TryParse(word, NumberStyles.Float, CultureInfo.InvariantCulture, out double number) ? number : throw Wrong();
        }

        private Dictionary<string, object?> Members()
        {
            var all = new Dictionary<string, object?>();
            if (Take('}')) return all;
            while (true)
            {
                if (Next() != '"') throw Wrong();
                string key = Text();
                if (!Take(':')) throw Wrong();
                all[key] = Value();
                if (Take('}')) return all;
                if (!Take(',')) throw Wrong();
            }
        }

        private List<object?> Items()
        {
            var all = new List<object?>();
            if (Take(']')) return all;
            while (true)
            {
                all.Add(Value());
                if (Take(']')) return all;
                if (!Take(',')) throw Wrong();
            }
        }

        private string Text()
        {
            _i++; // the quote
            var text = new StringBuilder();
            while (true)
            {
                if (_i >= _s.Length) throw Wrong();
                char c = _s[_i++];
                if (c == '"') return text.ToString();
                if (c != '\\')
                {
                    text.Append(c);
                    continue;
                }

                if (_i >= _s.Length) throw Wrong();
                c = _s[_i++];
                if (c == 'u')
                {
                    if (_i + 4 > _s.Length || !ushort.TryParse(_s.Substring(_i, 4), NumberStyles.HexNumber, CultureInfo.InvariantCulture, out ushort code)) throw Wrong();
                    text.Append((char)code);
                    _i += 4;
                }
                else
                {
                    text.Append(c == 'n' ? '\n' : c == 't' ? '\t' : c == 'r' ? '\r' : c == 'b' ? '\b' : c == 'f' ? '\f' : c);
                }
            }
        }
    }
}
