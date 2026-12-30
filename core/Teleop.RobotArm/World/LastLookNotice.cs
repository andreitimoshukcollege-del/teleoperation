using System;
using System.Globalization;
using Teleop.RobotArm.Wire;

// C# 9: block-scoped namespace only, like the rest of Teleop.RobotArm.
namespace Teleop.RobotArm.World
{
    /// <summary>How the label looks: its colour says how much to trust the table.</summary>
    public enum LastLookColour : byte
    {
        White = 0,
        Amber = 1,
        Red = 2,
    }

    /// <summary>
    /// What a person in the simulated table reads of the live scan, and which things are drawn grey (docs/adr/0041 section 12), from
    /// RobotHost's 0x98 (<see cref="LastLookCodec"/>). The age goes on counting by this machine's clock when the messages stop, so silence
    /// never looks like a fresh look; it doesn't hold the message's way through the network. Nothing at all before the first message:
    /// a RobotHost without a live scan sends none. Allocation-free: every text is made once.
    /// </summary>
    public sealed partial class LastLookNotice
    {
        public const double AmberSeconds = 2;
        public const double RedSeconds = 5;

        /// <summary>A new text at most this often.</summary>
        public const double TextSeconds = 0.5;

        /// <summary>After this long without a message a lower sequence number is a RobotHost that started again, not an old datagram.</summary>
        public const double RestartSeconds = 1;

        public const string StartingText = "LIVE SCAN STARTING";
        public const string StoppedText = "LIVE SCAN STOPPED: THE REAL TABLE MAY HAVE CHANGED";
        private const int LongestSeconds = 600;
        private static readonly string[] Tenths = Texts(100, i => (i / 10.0).ToString("0.0", CultureInfo.InvariantCulture) + " S");
        private static readonly string[] Seconds = Texts(LongestSeconds, i => i.ToString(CultureInfo.InvariantCulture) + " S");
        private static readonly string Longest = Line("MORE THAN 10 MIN");

        private readonly bool[] _grey = new bool[256], _greyWas = new bool[256];
        private LiveScanStage _stage;
        private uint _sequence, _ageMs;
        private long _arrived, _textAt;

        /// <summary>A live scan was heard of.</summary>
        public bool Connected { get; private set; }

        /// <summary>A person is over the real table, as the last message says.</summary>
        public bool Person { get; private set; }

        /// <summary>What to show now; empty without a live scan.</summary>
        public string Text { get; private set; } = "";

        public LastLookColour Colour { get; private set; }

        /// <summary>The real place of this thing isn't known now.</summary>
        public bool IsGrey(byte id) => _grey[id];

        /// <summary>One message, as it came. An old one that comes late says nothing.</summary>
        public void Apply(LiveScanStage stage, bool person, uint sequence, uint ageMs, ReadOnlySpan<LastLookThing> things, long arrival, long ticksPerSecond)
        {
            if (Connected && unchecked((int)(sequence - _sequence)) <= 0 && arrival - _arrived <= RestartSeconds * ticksPerSecond) return;
            Connected = true;
            _stage = stage;
            Person = person;
            _sequence = sequence;
            _ageMs = ageMs;
            _arrived = arrival;
            _grey.CopyTo(_greyWas, 0);
            Array.Clear(_grey, 0, _grey.Length);
            if (stage == LiveScanStage.Starting) return;
            foreach (LastLookThing thing in things)
            {
                // A live scan that stopped turns nothing grey; what was grey then stays so.
                _grey[thing.Id] = !thing.Known && !thing.MovedInPractice && (stage == LiveScanStage.Looking || _greyWas[thing.Id]);
            }
        }

        /// <summary>One frame; true when the label changes.</summary>
        public bool Update(long now, long ticksPerSecond)
        {
            if (!Connected || (Text.Length > 0 && now - _textAt < TextSeconds * ticksPerSecond)) return false;
            string text;
            LastLookColour colour;
            if (_stage == LiveScanStage.Starting) (text, colour) = (StartingText, LastLookColour.White);
            else if (_stage == LiveScanStage.Stopped) (text, colour) = (StoppedText, LastLookColour.Red);
            else
            {
                double age = _ageMs / 1000.0 + Math.Max(0, now - _arrived) / (double)ticksPerSecond;
                text = age < 10 ? Tenths[(int)(age * 10)] : age < LongestSeconds ? Seconds[(int)age] : Longest;
                colour = age < AmberSeconds ? LastLookColour.White : age < RedSeconds ? LastLookColour.Amber : LastLookColour.Red;
            }

            if (ReferenceEquals(text, Text) && colour == Colour) return false;
            (Text, Colour, _textAt) = (text, colour, now);
            return true;
        }

        private static string Line(string age) => "LAST LOOK AT THE REAL TABLE " + age + " AGO";

        private static string[] Texts(int count, Func<int, string> age)
        {
            var texts = new string[count];
            for (int i = 0; i < count; i++) texts[i] = Line(age(i));
            return texts;
        }
    }
}
