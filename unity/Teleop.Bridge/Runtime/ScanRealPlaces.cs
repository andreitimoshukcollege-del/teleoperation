using System;
using System.Collections.Generic;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.Wire;
using Teleop.RobotArm.World;
using UnityEngine;
using UnityEngine.Rendering;
using CoreQuat = System.Numerics.Quaternion;
using CoreVec = System.Numerics.Vector3;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// A thing that is really elsewhere than the simulation has it (docs/adr/0041 section 10, "mark") stands a second time at its real place,
    /// see-through as a taken-up thing is, until the mark ends. <see cref="ScanWorldTwin"/> owns this and calls it each frame. The mesh is
    /// the thing's own, shared; an object and a material are made the first time one is needed and kept after that.
    /// </summary>
    internal sealed class ScanRealPlaces
    {
        /// <summary>At most this many are drawn at the same time.</summary>
        public const int Most = 8;

        private static readonly int DissolveId = Shader.PropertyToID("_Dissolve"), DissolveSideId = Shader.PropertyToID("_DissolveSide"),
            PartMovedId = Shader.PropertyToID("_PartMoved"), PartGreyId = Shader.PropertyToID("_PartGrey"), HighlightId = Shader.PropertyToID("_Highlight");

        private sealed class Place
        {
            public int Id; // 0: free
            public bool Marked;
            public GameObject Object;
            public MeshFilter Filter;
            public Material Material;
            public Mesh Of;
        }

        private readonly Place[] _places = new Place[Most];

        /// <summary>The see-through one of thing <paramref name="id"/>, null while it has none.</summary>
        public GameObject ObjectOf(byte id)
        {
            foreach (Place p in _places) if (p != null && p.Id == id && id != 0) return p.Object;
            return null;
        }

        public void Step(OperatorSideControls side, ScanWorldTwin twin, IReadOnlyList<ReconBuiltPart> parts)
        {
            for (int i = 0; i < Most; i++) if (_places[i] != null) _places[i].Marked = false;
            ReadOnlySpan<ObjectPose> marks = side.InScanWorld ? side.RealPlaces : default;
            for (int k = 0; k < marks.Length; k++)
            {
                ObjectPose mark = marks[k];
                ReconBuiltPart part = twin.Drawn(mark.Id, parts);
                if (part == null || part.Object == null || part.Material == null) continue;
                Place place = Find(mark.Id);
                if (place == null) break; // all taken
                if (place.Id != mark.Id || place.Object == null || place.Of != part.Mesh) Show(place, mark.Id, part);
                place.Marked = true;
                ScanPartPlace at = side.ScanWorld.PlaceOf(mark.Id, new RigidTransform(mark.X, mark.Y, mark.Z, mark.Qw, mark.Qx, mark.Qy, mark.Qz));
                Transform t = place.Object.transform;
                t.localPosition = new CoreVec(at.X, at.Y, at.Z).ToUnity();
                t.localRotation = new CoreQuat(at.Qx, at.Qy, at.Qz, at.Qw).ToUnity();
            }

            for (int i = 0; i < Most; i++) if (_places[i] != null && !_places[i].Marked) Hide(_places[i]);
        }

        /// <summary>The one that shows this thing already, else a free one; null when none is left.</summary>
        private Place Find(int id)
        {
            int free = -1;
            for (int i = 0; i < Most; i++)
            {
                Place p = _places[i];
                if (p != null && p.Id == id) return p;
                if (free < 0 && (p == null || p.Id == 0)) free = i;
            }

            return free < 0 ? null : _places[free] ?? (_places[free] = new Place());
        }

        private static void Show(Place place, int id, ReconBuiltPart part)
        {
            if (place.Object == null) // the first time, or it hung under a scan that is gone
            {
                place.Object = new GameObject("at its real place");
                place.Filter = place.Object.AddComponent<MeshFilter>();
                var renderer = place.Object.AddComponent<MeshRenderer>();
                if (place.Material == null) place.Material = new Material(part.Material) { name = "recon at its real place" };
                renderer.sharedMaterial = place.Material;
                renderer.shadowCastingMode = ShadowCastingMode.Off;
                renderer.receiveShadows = false;
            }

            place.Object.transform.SetParent(part.Object.transform.parent, false);
            place.Filter.sharedMesh = place.Of = part.Mesh;
            Material m = place.Material;
            m.CopyPropertiesFromMaterial(part.Material);
            m.EnableKeyword("RECON_DISSOLVE");
            m.SetFloat(DissolveId, ScanWorldTwin.CopyShare);
            m.SetFloat(DissolveSideId, 0f);
            m.SetFloat(PartMovedId, 1f); // never cut at the bench volume's edge
            m.SetFloat(HighlightId, 0f);
            m.SetFloat(PartGreyId, 0f);
            place.Object.SetActive(true);
            place.Id = id;
        }

        private static void Hide(Place place)
        {
            if (place.Id == 0) return;
            place.Id = 0;
            place.Of = null;
            if (place.Object == null) return;
            place.Object.SetActive(false);
            place.Filter.sharedMesh = null;
            place.Object.transform.SetParent(null, false);
        }

        public void Hide()
        {
            foreach (Place p in _places) if (p != null) Hide(p);
        }

        public void Free()
        {
            for (int i = 0; i < Most; i++)
            {
                if (_places[i] == null) continue;
                if (_places[i].Object != null) ReconSceneMeshes.Free(_places[i].Object);
                if (_places[i].Material != null) ReconSceneMeshes.Free(_places[i].Material);
                _places[i] = null;
            }
        }
    }
}
