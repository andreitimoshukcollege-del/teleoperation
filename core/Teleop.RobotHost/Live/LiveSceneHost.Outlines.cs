#nullable enable
using System;
using System.Collections.Generic;
using System.Numerics;
using Teleop.Core.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using Teleop.RobotHost.Recon;

namespace Teleop.RobotHost.Live
{
    /// <summary>
    /// The new things that may be a known one that is missing (docs/adr/0041 section 11). The corrector keeps them out of the
    /// simulation; the headset is told of them all the same, beside the added things (0x97, the second flag), and draws an outline.
    /// </summary>
    public sealed partial class LiveSceneHost
    {
        /// <summary>
        /// So long the reports must name a thing with a "could_be" before it is outlined. The shortest of 0.5, 1, 2 and 3 s: on 24
        /// recorded tables none of them showed an outline where nothing was, and a longer one only showed fewer.
        /// </summary>
        public const double OutlineAfterSeconds = 0.5;

        /// <summary>An outlined thing the reports don't list any more keeps its outline so long: a few reports may miss it.</summary>
        public const double OutlineKeptSeconds = 0.8;

        /// <summary>The same while a person is in the picture, whose hand may hide it, or while no report comes.</summary>
        public const double OutlineKeptUnseenSeconds = 2.0;

        /// <summary>A known thing told to have moved to within this of an outlined one, in x and y, is that one.</summary>
        private const float SamePlaceMetres = 0.05f;

        /// <summary>An outline is made anew when its thing's box has changed by more than this, once a second at most.</summary>
        private const float OutlineChangedMetres = 0.01f;

        private readonly SortedDictionary<byte, Outline> _outlines = new SortedDictionary<byte, Outline>();
        private readonly List<byte> _outlinesDone = new List<byte>();
        private bool _person;
        private long _lastHeard = long.MinValue;

        private sealed class Outline
        {
            public LiveNewThing Seen = null!;
            public long Since, Last, Made;

            /// <summary>Every known thing it was said to be, perhaps.</summary>
            public readonly HashSet<byte> CouldBe = new HashSet<byte>();
            public ReconOffer? Offer;
            public int FileBytes;
            public Vector3 Min, Max;

            /// <summary>Counted down from 255: the added thing's own files count up from 1.</summary>
            public byte Revision;
            public bool Shown;
        }

        /// <summary>A new report: which things may be known ones, and which of them were found to be.</summary>
        private void HearOutlines(LiveReport read, long now)
        {
            _person = read.Report.Person;
            _lastHeard = now;
            foreach (LiveNewThing thing in read.New)
            {
                bool known = _outlines.TryGetValue(thing.Id, out Outline? o);
                if (thing.CouldBe.Length == 0 && !(known && o!.Shown))
                {
                    _outlines.Remove(thing.Id); // the corrector adds it, and no outline was drawn
                    continue;
                }

                if (!known) _outlines[thing.Id] = o = new Outline { Since = now };
                o!.Seen = thing;
                o.Last = now;
                o.CouldBe.UnionWith(thing.CouldBe);
            }

            // One that is finished has left "new"; it keeps its outline until the simulation has it.
            foreach (LiveNewThing thing in read.Finished)
            {
                if (_outlines.TryGetValue(thing.Id, out Outline? o)) o.Last = now;
            }

            foreach (ReportedThing thing in read.Things)
            {
                if (thing.State != ReportedThingState.Moved) continue;
                foreach (KeyValuePair<byte, Outline> o in _outlines)
                {
                    if (!o.Value.CouldBe.Contains(thing.Id)) continue;
                    Vector3 off = thing.Pose.Position - o.Value.Seen.Place;
                    if (off.X * off.X + off.Y * off.Y > SamePlaceMetres * SamePlaceMetres) continue;
                    o.Value.Shown = false;
                    o.Value.Since = now; // still listed: it has to wait again
                }
            }
        }

        /// <summary>Which outlines are drawn now. An outline ends with the state that has the thing in the simulation.</summary>
        private void StepOutlines(long now)
        {
            if (_outlines.Count == 0) return;
            int shown = 0;
            foreach (KeyValuePair<byte, Outline> o in _outlines)
            {
                bool unseen = _person || now - _lastHeard > (long)(OutlineKeptSeconds * _tps);
                if (IsThere(o.Key) || now - o.Value.Last > (long)((unseen ? OutlineKeptUnseenSeconds : OutlineKeptSeconds) * _tps)) _outlinesDone.Add(o.Key);
                else if (o.Value.Shown) shown++;
            }

            foreach (byte id in _outlinesDone) _outlines.Remove(id);
            _outlinesDone.Clear();
            foreach (KeyValuePair<byte, Outline> pair in _outlines)
            {
                Outline o = pair.Value;
                if (!o.Shown)
                {
                    if (shown == ScanWorldPoses.MostMaybeNew || o.Seen.CouldBe.Length == 0 || o.Last - o.Since < (long)(OutlineAfterSeconds * _tps)) continue;
                    if (!Draw(pair.Key, o, now)) continue;
                    o.Shown = true;
                    shown++;
                }
                else if (now - o.Made >= _tps)
                {
                    Draw(pair.Key, o, now);
                }
            }
        }

        /// <summary>The outline's file for the hull seen last, unless the one there is still fits. False: there is none.</summary>
        private bool Draw(byte id, Outline o, long now)
        {
            Vector3 min = new Vector3(float.MaxValue), max = new Vector3(float.MinValue);
            foreach (Vector3 v in o.Seen.Hull) (min, max) = (Vector3.Min(min, v), Vector3.Max(max, v));
            Vector3 low = Vector3.Abs(min - o.Min), high = Vector3.Abs(max - o.Max), most = Vector3.Max(low, high);
            if (o.Offer != null && Math.Max(most.X, Math.Max(most.Y, most.Z)) <= OutlineChangedMetres) return true;
            o.Made = now;
            try
            {
                NewThingFile file = NewThingFile.Outline(NameOf(id), o.Seen.Hull, DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
                (o.Offer, o.FileBytes, o.Min, o.Max) = (ReconOffer.Unchecked(file.Bytes, NameOf(id)), file.Bytes.Length, min, max);
            }
            catch (FormatException e)
            {
                SayOnce("outline", $"new thing {id} got no outline: {e.Message}");
                return o.Offer != null;
            }

            _files[o.Offer.Key] = o.Offer;
            o.Revision = o.Revision <= FirstRevision + 1 ? byte.MaxValue : (byte)(o.Revision - 1);
            return true;
        }

        /// <summary>The outlined things for the headset's list, and the end of those listed before.</summary>
        private void ListOutlines(List<ExtraPart> list)
        {
            foreach (KeyValuePair<byte, Outline> o in _outlines)
            {
                if (!o.Value.Shown) continue;
                list.RemoveAll(p => p.Id == o.Key); // asked for, but not in the simulation yet
                list.Add(new ExtraPart(o.Key, o.Value.Revision, false, (uint)o.Value.FileBytes, o.Value.Offer!.Sha256, true));
            }

            foreach (ExtraPart before in _list)
            {
                if (!list.Exists(p => p.Id == before.Id)) list.Add(before.Maybe ? Ended(before) : before);
            }

            list.Sort((a, b) => a.Id.CompareTo(b.Id));
        }

        private static ExtraPart Ended(in ExtraPart part)
        {
            Span<byte> sha = stackalloc byte[ExtraPartsCodec.Sha256Bytes];
            part.CopySha256To(sha);
            return new ExtraPart(part.Id, part.Revision, false, part.Bytes, sha);
        }
    }
}
