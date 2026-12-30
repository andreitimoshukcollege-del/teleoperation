using System;
using System.Threading.Tasks;
using Teleop.Core.Reconstruction;
using Teleop.RobotArm.Types;
using Teleop.RobotArm.World;
using UnityEngine;
using UnityEngine.Rendering;
using CoreVec = System.Numerics.Vector3;

// C# 9: block-scoped namespace only, like the rest of unity/.
namespace Teleop.Bridge
{
    /// <summary>
    /// A small teal mark over each thing of the simulated scan that the arm can push, while the robot is off (docs/adr/0041):
    /// <see cref="ScanReach"/> is asked once per scan, on a worker thread, and <see cref="ScanReachNotice"/> says what is to be seen.
    /// All marks are one mesh with one material, the scan's own shader: one draw call, and none while no mark shows.
    /// </summary>
    internal sealed class ScanReachMarks
    {
        private const float HalfWidth = 0.007f, HalfHeight = 0.011f, AboveThing = 0.025f; // metres
        private static readonly Color Teal = new Color(0.25f, 0.85f, 0.75f);

        private readonly ScanReachNotice _notice = new ScanReachNotice();
        private Task<ReachOfThing[]> _asked;
        private bool _started;
        private GameObject _object;
        private Mesh _mesh;
        private Material _material;
        private int[] _indices;

        /// <summary>The count of things in reach while it is to be said, else empty.</summary>
        public string Text => _notice.Text;

        /// <summary>The marks while any is shown, else null.</summary>
        public GameObject Shown { get; private set; }

        /// <summary>Another scan is drawn, or none: its answers and marks go.</summary>
        public void Forget()
        {
            _asked = null; // a worker still at it finishes for nobody
            _started = false;
            _notice.Set(null);
            Shown = null;
            if (_object != null) ReconSceneMeshes.Free(_object);
            if (_mesh != null) ReconSceneMeshes.Free(_mesh);
            if (_material != null) ReconSceneMeshes.Free(_material);
            _object = null;
            _mesh = null;
            _material = null;
        }

        /// <summary>One frame, after the scan's things have their places.</summary>
        public void Step(OperatorSideControls side, ReconSceneBridge scene)
        {
            if (!_started)
            {
                if (side.ScanWorld.Mode != ScanWorldMode.Running || !(side.ReachProfile is RobotArmProfile profile)) return;
                _started = true;
                ReconScan scan = scene.Scan;
                _asked = Task.Run(() => ScanReach.Of(scan, profile));
            }

            if (_asked != null && _asked.IsCompleted)
            {
                Task<ReachOfThing[]> done = _asked;
                _asked = null;
                if (done.IsFaulted) Debug.LogWarning($"[world] what the arm can reach is not known: {done.Exception?.GetBaseException().Message}");
                else Build(done.Result, scene);
            }

            if (_notice.Update(side.ScanWorld, side.MotionOn)) Show();
        }

        private void Build(ReachOfThing[] answers, ReconSceneBridge scene)
        {
            _notice.Set(answers);
            int can = 0;
            foreach (ReachOfThing one in answers) can += one.Answer == ReachAnswer.Reachable ? 1 : 0;
            Debug.Log($"[world] the arm can push {can} of the {answers.Length} things");
            if (can == 0) return;

            // Every thing has its eight faces in the mesh; the triangles of those without a mark are empty.
            var vertices = new Vector3[answers.Length * 24];
            var normals = new Vector3[vertices.Length];
            _indices = new int[vertices.Length];
            for (int i = 0; i < answers.Length; i++)
            {
                ReconScanPart part = scene.Scan.Parts[answers[i].Index];
                CoreVec middle = (part.BoundsMin + part.BoundsMax) / 2f;
                Vector3 at = new CoreVec(middle.X, middle.Y, part.BoundsMax.Z + AboveThing + HalfHeight).ToUnity();
                for (int face = 0; face < 8; face++)
                {
                    float x = (face & 1) == 0 ? 1f : -1f, y = (face & 2) == 0 ? 1f : -1f, z = (face & 4) == 0 ? 1f : -1f;
                    int v = i * 24 + face * 3;
                    bool turned = x * y * z < 0f; // Unity's front faces are clockwise
                    vertices[v] = at + new Vector3(x * HalfWidth, 0f, 0f);
                    vertices[v + (turned ? 2 : 1)] = at + new Vector3(0f, y * HalfHeight, 0f);
                    vertices[v + (turned ? 1 : 2)] = at + new Vector3(0f, 0f, z * HalfWidth);
                    Vector3 normal = new Vector3(x / HalfWidth, y / HalfHeight, z / HalfWidth).normalized;
                    normals[v] = normals[v + 1] = normals[v + 2] = normal;
                }
            }

            _mesh = new Mesh { name = "recon in reach", indexFormat = IndexFormat.UInt16, vertices = vertices, normals = normals, uv = new Vector2[vertices.Length] };
            _material = new Material(scene.PartTemplate) { name = "recon in reach" };
            _material.SetColor("_BaseColor", Teal);
            _material.SetFloat("_PartMoved", 1f); // the bench volume's edge does not cut it
            _object = new GameObject("in reach");
            _object.transform.SetParent(scene.PartsRoot, false);
            _object.AddComponent<MeshFilter>().sharedMesh = _mesh;
            var renderer = _object.AddComponent<MeshRenderer>();
            renderer.sharedMaterial = _material;
            renderer.shadowCastingMode = ShadowCastingMode.Off;
            renderer.receiveShadows = false;
            _object.SetActive(false);
        }

        private void Show()
        {
            if (_object == null) return;
            bool any = false;
            for (int i = 0; i < _notice.Count; i++)
            {
                bool marked = _notice.Marked(i);
                any |= marked;
                for (int k = i * 24; k < i * 24 + 24; k++) _indices[k] = marked ? k : 0;
            }

            _mesh.SetIndices(_indices, MeshTopology.Triangles, 0, true);
            _object.SetActive(any);
            Shown = any ? _object : null;
        }
    }
}
