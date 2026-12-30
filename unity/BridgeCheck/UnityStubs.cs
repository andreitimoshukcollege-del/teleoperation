// Hand-written stand-ins for the Unity API surface (and for the Bridge adapters that are not
// themselves compiled here), so the real Bridge sources can be compiled headlessly against the
// real Core assemblies. See README.md in this folder before changing anything here.
//
// THE ONE RULE: a stub exists to make a Bridge file's Core usage compilable. It must never make a
// Bridge file compile in a way Unity would not. So:
//
//   - Copy signatures from the real thing (UnityEngine's documented API, or the real Bridge file
//     named in the comment), never from what happens to make the error go away. A stub whose
//     signature has drifted turns this gate into a source of false confidence, which is worse
//     than not having it -- root CLAUDE.md invariant 10's argument, applied to this file.
//   - Bodies are irrelevant and should stay trivial. Nothing here runs; only the signatures are
//     ever type-checked.
//   - Add only members that a compiled Bridge file actually touches. A speculative stub is an
//     unverified claim about Unity's API sitting in the repo forever.
//
// When `just bridge-check` fails on a missing member here rather than on a real disagreement with
// Core, that is the expected maintenance cost of the gate, not a defect. Add the member and move
// on. What it must never do is fail silently.
using System;
using Teleop.Core.Contracts;
using Teleop.Core.Types;

namespace UnityEngine
{
    public class Object
    {
        public static void Destroy(Object obj) { }
        // ReconSceneMeshes: frees what it made, in edit mode too (the editor preview), and names it.
        public static void DestroyImmediate(Object obj) { }
        public string name { get; set; }
    }

    public class Transform : Object
    {
        public Vector3 position { get; set; }
        public Vector3 localScale { get; set; }
        public Quaternion rotation { get; set; }
        public Vector3 InverseTransformPoint(Vector3 p) => default;
        public Vector3 TransformPoint(Vector3 p) => default;
        // SerialChainArmRig and SerialChainOperatorBridge: the twin's joints and the target markers.
        public Vector3 localPosition { get; set; }
        public Quaternion localRotation { get; set; }
        public GameObject gameObject => null;
        public void SetPositionAndRotation(Vector3 position, Quaternion rotation) { }
        public T GetComponentInChildren<T>() where T : class => null;
        // ReconSceneBridge / ReconSceneMeshes: the scan's parts under its root.
        public Transform parent { get; set; }
        public void SetParent(Transform parent, bool worldPositionStays) { }
        // ReconSceneBridge (lifted controls): a control's renderers, and the scan root's matrix for the worker.
        public T[] GetComponentsInChildren<T>(bool includeInactive) where T : class => null;
        public Matrix4x4 localToWorldMatrix => default;
    }

    public sealed class GameObject : Object
    {
        public void SetActive(bool value) { }
        public bool activeSelf => false;
        // ReconSceneBridge / ReconSceneMeshes: a GameObject per scan part, made at run time.
        public GameObject() { }
        public GameObject(string name) { }
        public Transform transform => null;
        public bool activeInHierarchy => false;
        // ScanWorldTwin: where the word of a faint thing goes.
        public T GetComponent<T>() where T : class => null;
        public T AddComponent<T>() where T : Component => null;
    }

    // SerialChainOperatorBridge.Recentre: the headset's pose.
    public sealed class Camera : Component { public static Camera main => null; }
    public struct Vector3
    {
        public float x, y, z;
        public Vector3(float x, float y, float z) { this.x = x; this.y = y; this.z = z; }
        public static Vector3 operator +(Vector3 a, Vector3 b) => default;
        public static Vector3 operator -(Vector3 a, Vector3 b) => default;
        public static Vector3 operator *(Vector3 a, float d) => default;
        public static bool operator ==(Vector3 a, Vector3 b) => false;
        public static bool operator !=(Vector3 a, Vector3 b) => true;
        public override bool Equals(object o) => false;
        public override int GetHashCode() => 0;
        public static Vector3 zero => default;
        public static Vector3 right => default;
        public static Vector3 forward => default;
        // ReconSceneBridge (the room's floor): world down in the scan root's frame.
        public static Vector3 up => default;
        // ReconSceneBridge (lifted controls): a scan normal's length after the root's scale.
        public float magnitude => 0f;
        // ScanReachMarks: the marks' faces.
        public Vector3 normalized => default;
        // ReconSceneBridge (keep-out boxes): corners into a box's frame, and the box's limits.
        public static Vector3 operator -(Vector3 a) => default;
        public static Vector3 Min(Vector3 lhs, Vector3 rhs) => default;
        public static Vector3 Max(Vector3 lhs, Vector3 rhs) => default;
    }

    // ReconSceneBridge (keep-out boxes): the shader's world-to-box rows and its clip limits.
    public struct Vector4
    {
        public float x, y, z, w;
        public Vector4(float x, float y, float z, float w) { this.x = x; this.y = y; this.z = z; this.w = w; }
    }

    // ReconSceneBridge (keep-out boxes): the shader's globals.
    public sealed class Shader : Object
    {
        public static int PropertyToID(string name) => 0;
        public static void SetGlobalFloat(int nameID, float value) { }
        public static void SetGlobalVector(int nameID, Vector4 value) { }
        public static void SetGlobalVectorArray(int nameID, Vector4[] values) { }
    }
    public struct Quaternion
    {
        public static Quaternion Inverse(Quaternion q) => default;
        public static Quaternion AngleAxis(float angle, Vector3 axis) => default;
        public static Quaternion Euler(float x, float y, float z) => default;
        public Vector3 eulerAngles => default;
        public static Quaternion operator *(Quaternion a, Quaternion b) => default;
        public static Vector3 operator *(Quaternion q, Vector3 v) => default;
        public static Quaternion identity => default;
    }

    // ReconSceneBridge (lifted controls): the scan root's local-to-world matrix, applied on the worker.
    public struct Matrix4x4
    {
        public Vector3 MultiplyPoint3x4(Vector3 point) => default;
        public Vector3 MultiplyVector(Vector3 vector) => default;
        // ReconSceneBridge (keep-out boxes): a box's world-to-unit-cube matrix, uploaded as rows.
        public static Matrix4x4 Scale(Vector3 vector) => default;
        public static Matrix4x4 Translate(Vector3 vector) => default;
        public static Matrix4x4 Rotate(Quaternion q) => default;
        public static Matrix4x4 operator *(Matrix4x4 lhs, Matrix4x4 rhs) => default;
        public Vector4 GetRow(int index) => default;
    }

    // ReconSceneBridge (lifted controls): a control's footprint on the bench, in world x and z.
    public struct Rect
    {
        public Rect(float x, float y, float width, float height) { }
        public static Rect zero => default;
        public static Rect MinMaxRect(float xmin, float ymin, float xmax, float ymax) => default;
        public float xMin { get => 0f; set { } }
        public float yMin { get => 0f; set { } }
        public float xMax { get => 0f; set { } }
        public float yMax { get => 0f; set { } }
    }

    // ReconSceneBridge (lifted controls): a control's renderers' world bounds.
    public struct Bounds
    {
        public Vector3 min { get; set; }
        public Vector3 max { get; set; }
        // ReconSceneBridge (keep-out boxes): the controls' boxes, merged.
        public Vector3 center { get; set; }
        public Vector3 extents { get; set; }
        public Vector3 size { get; set; }
        public void SetMinMax(Vector3 min, Vector3 max) { }
        public void Encapsulate(Bounds bounds) { }
    }

    public struct Vector2
    {
        public float x, y;
        public Vector2(float x, float y) { this.x = x; this.y = y; }
    }

    // SerialChainOperatorBridge: the target markers' colour.
    public struct Color
    {
        public Color(float r, float g, float b) { }
        // ReconSceneMeshes: a textured part's tint, and the violet as a flat colour.
        public static Color white => default;
    }

    // ReconSceneMeshes: the atlas texels it tints and the mip levels it makes.
    public struct Color32
    {
        public byte r, g, b, a;
        public Color32(byte r, byte g, byte b, byte a) { this.r = r; this.g = g; this.b = b; this.a = a; }
        public static implicit operator Color(Color32 c) => default;
    }

    // ReconSceneMeshes: the scan's meshes.
    public enum MeshTopology { Triangles = 0, Quads = 2, Lines = 3, LineStrip = 4, Points = 5 }
    public sealed class Mesh : Object
    {
        public Mesh() { }
        public Rendering.IndexFormat indexFormat { get; set; }
        public Vector3[] vertices { get; set; }
        public Vector3[] normals { get; set; }
        public Vector2[] uv { get; set; }
        public void SetIndices(int[] indices, MeshTopology topology, int submesh, bool calculateBounds = true, int baseVertex = 0) { }
        public void UploadMeshData(bool markNoLongerReadable) { }
    }
    public sealed class MeshFilter : Component { public Mesh sharedMesh { get; set; } }
    public sealed class MeshRenderer : Renderer { }
    public sealed class MaterialPropertyBlock { public void SetColor(string name, Color value) { } }
    [AttributeUsage(AttributeTargets.Class)] public sealed class DefaultExecutionOrderAttribute : Attribute { public DefaultExecutionOrderAttribute(int order) { } }
    public static class JsonUtility { public static T FromJson<T>(string json) => default; }

    public class Component : Object
    {
        public Transform transform => null;
        public T GetComponent<T>() where T : class => null;
        public GameObject gameObject => null;
        public T GetComponentInChildren<T>() where T : class => null;
    }

    // CameraFeedBridge: texture decode and the panel it is drawn on.
    public class Texture : Object
    {
        public virtual int width { get; set; }
        public virtual int height { get; set; }
        // ReconSceneMeshes: how a scan atlas is sampled.
        public TextureWrapMode wrapMode { get; set; }
        public FilterMode filterMode { get; set; }
        public int anisoLevel { get; set; }
    }

    public enum TextureFormat { RGB24 = 3, RGBA32 = 4 }
    public enum TextureWrapMode { Repeat = 0, Clamp = 1, Mirror = 2, MirrorOnce = 3 }
    public enum FilterMode { Point = 0, Bilinear = 1, Trilinear = 2 }

    public sealed class Texture2D : Texture
    {
        public Texture2D(int width, int height, TextureFormat textureFormat, bool mipChain) { }
        // ReconSceneMeshes: a scan atlas with the mip levels it makes itself.
        public Texture2D(int width, int height, TextureFormat textureFormat, int mipCount, bool linear) { }
        public Color32[] GetPixels32() => null;
        public void SetPixels32(Color32[] colors, int miplevel) { }
        public void Apply(bool updateMipmaps, bool makeNoLongerReadable) { }
    }

    // UnityEngine.ImageConversion (ImageConversionModule): LoadImage is an extension method in 2022.3.
    public static class ImageConversion
    {
        public static bool LoadImage(this Texture2D tex, byte[] data, bool markNonReadable) => false;
        public static bool LoadImage(this Texture2D tex, byte[] data) => false;
    }

    public class Material : Object
    {
        public Texture mainTexture { get; set; }
        // ReconSceneMeshes: a material per scan part, from the scene's unlit template.
        public Material(Material source) { }
        public void SetTexture(string name, Texture value) { }
        public void SetColor(string name, Color value) { }
        // ReconSceneMeshes: the scan shader's _Shade, off for a part marked unlit.
        public void SetFloat(string name, float value) { }
        // ScanWorldTwin: _PartMoved, by its cached id.
        public void SetFloat(int nameID, float value) { }
        // ReconSceneMeshes: a ghost part's transparent blend; ReconSceneBridge: the crossfade's dither keyword.
        public int renderQueue { get; set; }
        public void SetOverrideTag(string tag, string value) { }
        public void SetShaderPassEnabled(string passName, bool enabled) { }
        public void EnableKeyword(string keyword) { }
        public void DisableKeyword(string keyword) { }
        // ScanWorldTwin: the copy in the hand takes the held part's look.
        public void CopyPropertiesFromMaterial(Material mat) { }
    }
    public class Renderer : Component
    {
        public Material material { get; set; }
        public void SetPropertyBlock(MaterialPropertyBlock block) { }
        // ReconSceneMeshes and ReconSceneBridge: the scan's renderers, and the bench parts it hides.
        public Material sharedMaterial { get; set; }
        public Rendering.ShadowCastingMode shadowCastingMode { get; set; }
        public bool receiveShadows { get; set; }
        // ReconSceneBridge (lifted controls): a control's world footprint.
        public Bounds bounds => default;
        // ReconSceneBridge (keep-out boxes): a protected object's renderers in their own frames.
        public Bounds localBounds { get; set; }
        public bool enabled { get; set; }
    }
    public class Behaviour : Component { public bool enabled { get; set; } }
    public class MonoBehaviour : Behaviour { }

    [AttributeUsage(AttributeTargets.Field)] public sealed class SerializeField : Attribute { }
    [AttributeUsage(AttributeTargets.Field)] public sealed class HeaderAttribute : Attribute { public HeaderAttribute(string h) { } }
    [AttributeUsage(AttributeTargets.Field)] public sealed class TooltipAttribute : Attribute { public TooltipAttribute(string t) { } }
    [AttributeUsage(AttributeTargets.Field)] public sealed class MinAttribute : Attribute { public MinAttribute(float m) { } }
    [AttributeUsage(AttributeTargets.Field)] public sealed class RangeAttribute : Attribute { public RangeAttribute(float a, float b) { } }

    public static class Mathf
    {
        public const float Rad2Deg = 57.29578f;
        public static float DeltaAngle(float current, float target) => 0f;
        public static bool Approximately(float a, float b) => a == b;
        // ReconSceneBridge (lifted controls): footprints, percentiles and the lift's limits.
        public static float Min(float a, float b) => 0f;
        // ReconSceneBridge: the crossfade's progress.
        public static float Clamp01(float value) => 0f;
        public static int Min(int a, int b) => 0;
        public static float Max(float a, float b) => 0f;
        public static float Clamp(float value, float min, float max) => 0f;
    }
    public static class Time { public static float unscaledTime => 0f; public static float unscaledDeltaTime => 0f; }

    public static class Debug
    {
        public static void Log(object message) { }
        public static void LogWarning(object message) { }
        public static void LogError(object message) { }
        public static void LogError(object message, Object context) { }
    }

    public static class Application
    {
        public static string persistentDataPath => string.Empty;
        public static string productName => string.Empty;
        public static string version => string.Empty;
        public static bool isEditor => false;
        public static bool isPlaying => false;
        public static event Action onBeforeRender { add { } remove { } }
    }

    public static class SystemInfo
    {
        public static string deviceModel => string.Empty;
    }

    public class TextAsset : Object { public string text => string.Empty; public byte[] bytes => new byte[0]; }

    public static class Resources
    {
        public static T Load<T>(string path) where T : Object => null;
    }
}

namespace UnityEngine.Rendering
{
    // ReconSceneMeshes: 32-bit indices for parts over 65535 vertices; no shadows from the scan.
    public enum IndexFormat { UInt16 = 0, UInt32 = 1 }
    public enum ShadowCastingMode { Off = 0, On = 1, TwoSided = 2, ShadowsOnly = 3 }
    // ReconSceneMeshes: a ghost part's blend, culling and queue.
    public enum BlendMode { Zero = 0, One = 1, SrcAlpha = 5, OneMinusSrcAlpha = 10 }
    public enum CullMode { Off = 0, Front = 1, Back = 2 }
    public enum RenderQueue { Background = 1000, Geometry = 2000, AlphaTest = 2450, Transparent = 3000, Overlay = 4000 }
}

namespace Teleop.Bridge
{
    // Signatures copied from the real files, which are NOT compiled here.
    public sealed class UnityMonotonicClock : ITimeAuthority
    {
        public long TicksPerSecond => 10_000_000L;
        public long NowTicks => 0L;
    }

    public sealed class DisplayCalibrationConfig { }

    public static class ConfigLoader
    {
        public static DisplayCalibrationConfig Load() => null;
        public static T Load<T>(string resourceName, string overrideFileName, T fallback) where T : class => fallback;
    }

    public sealed class XrDisplayTimeProvider
    {
        public long GetDisplayOffsetTicks(ITimeAuthority clock, DisplayCalibrationConfig config) => 0L;
    }

    public sealed class UnityMetricSink : IMetricSink, IDisposable
    {
        public UnityMetricSink(int hudCapacity, string tlogPath, long ticksPerSecond, ulong sessionId) { }
        public void Record(string name, double value, long ticks) { }
        public void WriteLatencyTrace(LatencyTrace trace) { }
        public void Dispose() { }
    }

    public static class CoordConversion
    {
        public static System.Numerics.Vector3 ToCore(this UnityEngine.Vector3 v) => default;
        public static UnityEngine.Vector3 ToUnity(this System.Numerics.Vector3 v) => default;
        public static System.Numerics.Quaternion ToCore(this UnityEngine.Quaternion q) => default;
        public static UnityEngine.Quaternion ToUnity(this System.Numerics.Quaternion q) => default;
        public static Pose ToCorePose(this UnityEngine.Transform t) => Pose.Identity;
        public static void ApplyTo(this Pose p, UnityEngine.Transform t) { }
    }
}

namespace Teleop.Bridge
{
    // JetRoverArmRig: only the members JetRoverOperatorBridge touches.
    public sealed class JetRoverArmRig : UnityEngine.MonoBehaviour
    {
        public UnityEngine.Transform BaseAnchor => null;
        public void ApplyAngles(float baseYaw, float proximalPitch, float distalPitch, float upperPitch, bool wasClamped) { }
        public void ApplyAngles(float baseYaw, float proximalPitch, float distalPitch, float upperPitch, bool wasClamped, bool pitchAdjusted) { }
    }

    public sealed class UdpTransport : Teleop.Core.Contracts.ITransport
    {
        public UdpTransport(int localPort, System.Net.IPEndPoint remoteEndPoint, int maxPayloadBytes, Teleop.Core.Contracts.ITimeAuthority clock) { }
        public int MaxPayloadBytes => 128;
        public bool Send(System.ReadOnlySpan<byte> payload, long nowTicks) => true;
        public bool TryReceive(long nowTicks, System.Span<byte> destination, out int byteCount, out long arrivalTicks) { byteCount = 0; arrivalTicks = 0; return false; }
        public void Reset() { }
        public void Dispose() { }
    }
}
