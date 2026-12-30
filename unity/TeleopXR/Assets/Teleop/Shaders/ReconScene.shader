// The scene scan's look on the headset (docs/recon-scan-format.md, "Tags, and how the headset draws them"; ReconSceneMeshes).
// Unlit cost class: one texture sample, one dot product, no lights, no shadows, no fog. Shading from the file's own normals
// against a fixed light direction, with an ambient floor, so a scanned box reads as a box and not as a flat slab. _Shade 0
// draws a part flat, for parts the file marks unlit. Double-sided by default: a back face is shaded with its normal turned
// toward the viewer.
//
// Completed texels (decision 8: colour the scan invented) are never drawn as measured. The texture's alpha carries the
// completion (1 = a camera saw it, 0 = completed; ReconSceneMeshes writes it from the completion PNG), and such texels are
// drawn muted with fine violet hatching, so they read as "not seen" without a flat violet wash over the table. The lines
// are laid in the part's own space (the robot's frame, where its vertices are), so they stay on a part that moves.
// _CompletedAll marks a whole part completed (a completed part without a completion PNG).
//
// Moved (_PartMoved 1): the simulation has the part somewhere else than the scan saw it (docs/adr/0041). It is never cut:
//   - the bench volume does not clip it, so a part lifted or carried out of the volume stays whole;
//   - a control's box draws it faint instead of dropping it, with the same reach. A hole in a thing the operator pushes or
//     holds would read as damage or as a lost thing; faint, both it and the label under it can be read.
//   The soft boxes are as for any part. The material's buffer holds the property, so a part's own material and a
//   MaterialPropertyBlock both work (a block takes its renderer out of the SRP batcher).
//
// Grey (_PartGrey 1): the live scan does not know now where the real thing is (docs/adr/0041 section 12). Its own picture, most
// of its colour gone, drawn together to a middle grey under dark stripes (ReconGrey*), so a white or black thing changes as well
// and none of them passes for a thing of that colour. Never see-through: only the colour changes, not the depth, the alpha or what is cut.
//
// Room (_Room > 0): the scan's room around the bench (backdrop, floor, surroundings, the camera rig), drawn as context.
// Never clipped to the bench volume. Every box, soft or hard, drops a room fragment anywhere in front of it or inside it
// (not faint, not only within ReconControlReach): the room is context, so a control, a screen or the card is never behind
// any of it (round 6: the 12-03 surroundings stand where the right console is). Its invented texels get no hatching: they are
// greyed (_RoomDesaturate) and dimmed (_RoomUnseen), so the orbit renders' fog-grey surround reads darker than what the
// cameras saw, which keeps its own colour. ReconSceneMeshes softens the alpha's seen/invented edge over a few texels, so
// the switch ramps where the file's colour fades into fog. Two more limits (ReconRoomLimits), for anything the room puts
// near the operator:
//   - nothing is drawn within _RoomHeadClear (m, horizontal, any height) of the eye, fading out over the next 0.1 m, so
//     the operator never stands inside a scanned tripod (0 for the floor);
//   - a room fragment in front of the bench volume (_ReconClipMin/Max: the bench, the arm's reach above it, the controls
//     on it) from the eye is drawn faint, like one in front of a soft box, so the room never hides the bench or the robot;
//     except at table height (at most ReconRoomTableBand over the volume's floor, i.e. 3 cm over the bench top): the scan's
//     table beside and under the bench (support_extension) stays solid where it takes the hidden bench top's place, since
//     it can only cover the underside of what stands on the bench.
//
// Ghost (_Ghost > 0): a part whose colour is almost all invented is drawn as an outline, not a wall: faces at a low alpha in
// a flat _GhostColor plus a rim where they turn edge-on (_Rim), and ReconSceneMeshes adds a child mesh of bands along its
// feature edges drawn with the same shader at a higher _Ghost and no rim. Alpha blended, no depth write, back faces culled,
// queued before text (2900), so a completed column stays visible without hiding the console or the arm.
//
// Keep-out (globals set by ReconSceneBridge, the same for every scan material):
//   _ReconClipOn / _ReconClipMin / _ReconClipMax: the bench volume; the scan is drawn only inside it.
//   _ReconProtectCount / _ReconProtectRow0..2: up to 16 oriented boxes (ReconSceneBridge.MaxProtectBoxes), each as the rows of a world-to-unit-cube matrix. A
//   fragment is "in front of" a box when the ray from the eye (this eye: GetCameraPositionWS) through it still meets the box
//   at or past the fragment. Fragments behind a box are always kept.
//   - The first _ReconProtectSoftCount boxes (the camera screens, the card, the toast): a fragment in front of one is drawn
//     faint, not dropped (round-2 review N4): an opaque part keeps a fixed ReconFaint share of its pixels through a
//     screen-space dither, a ghost's alpha is capped at it, so a real object in front of the card keeps its silhouette and
//     the words stay readable through it.
//   - The rest (the bench controls and their labels, each box starting above its control's base so the bench in front stays):
//     only a fragment inside the box or at most ReconControlReach in front of it is dropped, the scan lump that would bury a
//     label; an object standing farther in front of a control is kept whole. A ghost (its colour invented, an outline
//     only) is dropped anywhere in front of a control, so its rim never crosses a button or its label.
//   Both passes test it (with the same dither), so depth agrees with colour.
// Ghost limits (_Ghost > 0 only): nothing above _ReconGhostCeiling (world y; 0 none), and only the rim inside
//   _ReconGhostRimBox (world x min, z min, x max, z max) or in front of it from the eye (the ray through the fragment meets
//   the plane y = _ReconGhostRimFloor inside the box; below -1000 for none), so a ghost never stands as a wall over the
//   right console (round-2 review N1), nor one beside it that is taller than the eye's line over it.
//
// Crossfade: with RECON_DISSOLVE, a screen-space dither keeps a _Dissolve share of the pixels. A scan fading in uses side 0
// and the one fading out side 1 with the complementary share, so each pixel draws exactly one of the two: no blending, no
// sorting, depth stays right. _Highlight pulses a part in the "changed" yellow at 1 Hz: the body tinted before shading (at most
// 0.65, so its faces keep their light and dark and the part keeps its shape), the rim in full yellow.
//
// Kept in the player by the template material the scene's ReconSceneBridge references (ReconSceneUnlit.mat).
Shader "Teleop/ReconScene"
{
    Properties
    {
        _BaseMap ("Colour (alpha: 1 seen, 0 completed)", 2D) = "white" {}
        _BaseColor ("Tint", Color) = (1, 1, 1, 1)
        _Shade ("Normal shading (0 flat, 1 shaded)", Range(0, 1)) = 1
        _LightDir ("Toward the light (world)", Vector) = (-0.5, 0.8, -0.3, 0)
        _Ambient ("Ambient floor", Range(0, 1)) = 0.55
        _CompletedAll ("Whole part completed", Range(0, 1)) = 0
        _HatchColor ("Completed hatching", Color) = (0.62, 0.58, 0.72, 1)
        _HatchStrength ("Hatching line strength", Range(0, 1)) = 0.35
        _HatchPeriod ("Hatching period (m)", Float) = 0.05
        _HatchWidth ("Hatching line share", Range(0, 1)) = 0.15
        _Desaturate ("Completed colour desaturation", Range(0, 1)) = 0.7
        _Ghost ("Ghost alpha for completed texels (0 = opaque part)", Range(0, 1)) = 0
        _Rim ("Ghost rim alpha", Range(0, 1)) = 0
        _GhostColor ("Ghost colour", Color) = (0.72, 0.66, 0.92, 1)
        _Dissolve ("Dissolve share shown", Range(0, 1)) = 1
        _DissolveSide ("Dissolve side (0 fading in, 1 fading out)", Float) = 0
        _Highlight ("Changed highlight", Range(0, 1)) = 0
        _Room ("Room part (backdrop, floor, surroundings, rig): not clipped to the bench", Range(0, 1)) = 0
        _RoomUnseen ("Room: brightness kept by invented texels", Range(0, 1)) = 0.62
        _RoomDesaturate ("Room: invented colour toward grey", Range(0, 1)) = 0.85
        _RoomHeadClear ("Room: kept clear around the eye (m, horizontal; 0 none)", Range(0, 2)) = 0
        _HighlightColor ("Changed colour", Color) = (1, 0.84, 0.2, 1)
        _PartMoved ("Moved by the simulation (0 as scanned, 1 moved)", Float) = 0
        _PartGrey ("Real place not known now (0 known, 1 grey)", Range(0, 1)) = 0
        [Enum(UnityEngine.Rendering.CullMode)] _Cull ("Cull", Float) = 0
        [Enum(UnityEngine.Rendering.BlendMode)] _SrcBlend ("Src blend", Float) = 1
        [Enum(UnityEngine.Rendering.BlendMode)] _DstBlend ("Dst blend", Float) = 0
        _ZWrite ("Depth write", Float) = 1
    }

    SubShader
    {
        Tags { "RenderType" = "Opaque" "Queue" = "Geometry" "RenderPipeline" = "UniversalPipeline" "IgnoreProjector" = "True" }

        HLSLINCLUDE
        #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

        TEXTURE2D(_BaseMap);
        SAMPLER(sampler_BaseMap);

        CBUFFER_START(UnityPerMaterial)
            float4 _BaseMap_ST;
            half4 _BaseColor;
            half _Shade;
            float4 _LightDir;
            half _Ambient;
            half _CompletedAll;
            half4 _HatchColor;
            half _HatchStrength;
            float _HatchPeriod;
            half _HatchWidth;
            half _Desaturate;
            half _Ghost;
            half _Rim;
            half4 _GhostColor;
            half _Dissolve;
            half _DissolveSide;
            half _Highlight;
            half4 _HighlightColor;
            half _Room;
            half _RoomUnseen;
            half _RoomDesaturate;
            half _RoomHeadClear;
            half _PartMoved;
            half _PartGrey;
            half _Cull;
            half _SrcBlend;
            half _DstBlend;
            half _ZWrite;
        CBUFFER_END

        // A grey part's look: the share of its colour and of its contrast it keeps, the grey it is drawn to, and its stripes: how
        // many to a period of the hatching, their share of the surface and how dark they are. In linear light: 0.3 looks like a middle grey.
        #define ReconGreyColour 0.15
        #define ReconGreyContrast 0.4
        #define ReconGreyLevel 0.3
        #define ReconGreyStripes 2.5
        #define ReconGreyStripeShare 0.3
        #define ReconGreyStripeDark 0.45

        // Globals (ReconSceneBridge), outside the per-material buffer: one value for every scan material.
        float _ReconClipOn;
        float4 _ReconClipMin;
        float4 _ReconClipMax;
        float _ReconProtectCount;
        float _ReconProtectSoftCount;
        float _ReconGhostCeiling;
        float4 _ReconGhostRimBox;
        float _ReconGhostRimFloor;
        float4 _ReconProtectRow0[16];
        float4 _ReconProtectRow1[16];
        float4 _ReconProtectRow2[16];

        // The share of an opaque part's pixels kept in front of a soft box, and a ghost's alpha there.
        #define ReconFaint 0.3
        // A control's box drops fragments at most this far in front of it (metres).
        #define ReconControlReach 0.03
        // The room is solid up to this far over the bench volume's floor (metres; the floor is 2 cm under the bench top).
        #define ReconRoomTableBand 0.05

        // Interleaved gradient noise (Jimenez 2014): a dither in [0, 1) per pixel with no texture.
        float ReconDither(float2 pixel)
        {
            return frac(52.9829189 * frac(dot(pixel, float2(0.06711056, 0.00583715))));
        }

        // The faint share's dither: the same noise transposed and shifted, so it does not line up with the crossfade's.
        float ReconFaintDither(float2 pixel)
        {
            return ReconDither(pixel.yx + float2(7.0, 13.0));
        }

        // Drops scan fragments outside the bench volume and those a control's box claims (see the header); returns 1 where
        // the fragment is in front of a soft box (a screen, the card, the toast) and is to be drawn faint. The room is not
        // clipped, and any box drops a room fragment in front of it. A moved part is not clipped, and faint where a control's
        // box would drop it.
        half ReconKeepOut(float3 positionWS)
        {
            if (_ReconClipOn > 0.5 && _Room <= 0 && _PartMoved < 0.5)
            {
                float3 outside = step(positionWS, _ReconClipMin.xyz) + step(_ReconClipMax.xyz, positionWS);
                clip(0.5 - dot(outside, float3(1, 1, 1)));
            }
            float3 eye = GetCameraPositionWS();
            float3 ray = positionWS - eye;
            float rayLength = length(ray);
            int soft = (int)_ReconProtectSoftCount;
            int count = (int)_ReconProtectCount;
            bool hidden = false, faint = false;
            [loop] for (int i = 0; i < 16; i++)
            {
                if (i >= count) break;
                float4 r0 = _ReconProtectRow0[i], r1 = _ReconProtectRow1[i], r2 = _ReconProtectRow2[i];
                float3 o = float3(dot(r0.xyz, eye) + r0.w, dot(r1.xyz, eye) + r1.w, dot(r2.xyz, eye) + r2.w);
                float3 d = float3(dot(r0.xyz, ray), dot(r1.xyz, ray), dot(r2.xyz, ray));
                float3 inv = 1.0 / (abs(d) > 1e-6 ? d : (d >= 0 ? 1e-6 : -1e-6));
                float3 t0 = (-1.0 - o) * inv, t1 = (1.0 - o) * inv;
                float3 tn = min(t0, t1), tf = max(t0, t1);
                float tnear = max(max(tn.x, tn.y), tn.z), tfar = min(min(tf.x, tf.y), tf.z);
                bool front = tnear <= tfar && tfar >= 1.0; // in front of the box, or inside it
                if (_Room > 0) hidden = hidden || front;
                else if (i < soft) faint = faint || front;
                else
                {
                    bool claimed = front && (_Ghost > 0 || (tnear - 1.0) * rayLength <= ReconControlReach);
                    if (_PartMoved > 0.5) faint = faint || claimed;
                    else hidden = hidden || claimed;
                }
            }
            clip(hidden ? -1 : 1);
            return faint ? (half)1 : (half)0;
        }

        // The room's own limits (see the header): drops what is near the operator's head; returns 1 where the fragment is in
        // front of the bench volume from the eye and is to be drawn faint. 0 for anything not the room.
        half ReconRoomLimits(float3 positionWS, float2 pixel)
        {
            if (_Room <= 0) return 0;
            float3 eye = GetCameraPositionWS();
            if (_RoomHeadClear > 0) clip(length(positionWS.xz - eye.xz) - _RoomHeadClear - 0.1 * ReconDither(pixel));
            if (_ReconClipOn < 0.5 || positionWS.y <= _ReconClipMin.y + ReconRoomTableBand) return 0;
            float3 ray = positionWS - eye;
            float3 inv = 1.0 / (abs(ray) > 1e-6 ? ray : (ray >= 0 ? 1e-6 : -1e-6));
            float3 t0 = (_ReconClipMin.xyz - eye) * inv, t1 = (_ReconClipMax.xyz - eye) * inv;
            float3 tn = min(t0, t1), tf = max(t0, t1);
            float tnear = max(max(tn.x, tn.y), tn.z), tfar = min(min(tf.x, tf.y), tf.z);
            return tnear <= tfar && tfar >= 1.0 ? (half)1 : (half)0; // in front of the bench volume, or inside it
        }

        // A ghost's limits (see the header): drops it above the ceiling; returns 1 where only its rim is drawn.
        half ReconGhostLimits(float3 positionWS)
        {
            if (_Ghost <= 0) return 0;
            if (_ReconGhostCeiling > 0) clip(_ReconGhostCeiling - positionWS.y);
            float4 b = _ReconGhostRimBox;
            bool inside = positionWS.x > b.x && positionWS.x < b.z && positionWS.z > b.y && positionWS.z < b.w;
            float3 eye = GetCameraPositionWS();
            if (!inside && _ReconGhostRimFloor > -1000.0 && positionWS.y > _ReconGhostRimFloor && eye.y > positionWS.y)
            {
                float2 hit = eye.xz + (positionWS.xz - eye.xz) * ((eye.y - _ReconGhostRimFloor) / (eye.y - positionWS.y));
                inside = hit.x > b.x && hit.x < b.z && hit.y > b.y && hit.y < b.w;
            }
            return inside ? (half)1 : (half)0;
        }

        // Discards the pixels the other scan of a crossfade draws (see the header).
        void ReconDissolveClip(float2 pixel)
        {
            #if defined(RECON_DISSOLVE)
            float n = ReconDither(pixel);
            float keep = _DissolveSide < 0.5 ? (_Dissolve - n - 1e-5) : (n - (1.0 - _Dissolve));
            clip(keep);
            #endif
        }
        ENDHLSL

        Pass
        {
            Name "ReconScene"
            Tags { "LightMode" = "UniversalForward" }
            Cull [_Cull]
            ZWrite [_ZWrite]
            Blend [_SrcBlend] [_DstBlend]

            HLSLPROGRAM
            #pragma vertex Vert
            #pragma fragment Frag
            #pragma multi_compile_instancing
            #pragma multi_compile_local_fragment _ RECON_DISSOLVE

            struct Attributes
            {
                float4 positionOS : POSITION;
                float3 normalOS : NORMAL;
                float2 uv : TEXCOORD0;
                UNITY_VERTEX_INPUT_INSTANCE_ID
            };

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                float2 uv : TEXCOORD0;
                float3 normalWS : TEXCOORD1;
                float3 positionWS : TEXCOORD2;
                float hatch : TEXCOORD3; // hatching periods along the part's own diagonal
                UNITY_VERTEX_OUTPUT_STEREO
            };

            Varyings Vert(Attributes input)
            {
                Varyings output = (Varyings)0;
                UNITY_SETUP_INSTANCE_ID(input);
                UNITY_INITIALIZE_VERTEX_OUTPUT_STEREO(output);
                output.positionWS = TransformObjectToWorld(input.positionOS.xyz);
                output.positionCS = TransformWorldToHClip(output.positionWS);
                output.uv = TRANSFORM_TEX(input.uv, _BaseMap);
                output.normalWS = TransformObjectToWorldNormal(input.normalOS, false);
                output.hatch = (input.positionOS.x + input.positionOS.y + input.positionOS.z) / _HatchPeriod;
                return output;
            }

            half4 Frag(Varyings input, FRONT_FACE_TYPE face : FRONT_FACE_SEMANTIC) : SV_Target
            {
                UNITY_SETUP_STEREO_EYE_INDEX_POST_VERTEX(input);
                ReconDissolveClip(input.positionCS.xy);
                half faint = max(ReconKeepOut(input.positionWS), ReconRoomLimits(input.positionWS, input.positionCS.xy));
                half rimOnly = ReconGhostLimits(input.positionWS);
                if (_Ghost <= 0 && faint > 0) clip(ReconFaint - ReconFaintDither(input.positionCS.xy));

                half4 texel = SAMPLE_TEXTURE2D(_BaseMap, sampler_BaseMap, input.uv);
                half3 rgb = texel.rgb * _BaseColor.rgb;
                half completed = max(_CompletedAll, saturate((half)1 - texel.a));

                // Completed: muted colour under thin violet lines, diagonal in the part's space, anti-aliased and faded to their
                // average where they get finer than a pixel.
                float s = input.hatch;
                float w = max(fwidth(s), 1e-4);
                float d = abs(frac(s) - 0.5) * 2.0; // 0 mid-period, 1 at the line
                half line01 = (half)smoothstep(1.0 - _HatchWidth - w, 1.0 - _HatchWidth + w, d);
                line01 = lerp(line01, _HatchWidth, (half)saturate(w * 2.0 - 0.5));
                half grey = dot(rgb, half3(0.299, 0.587, 0.114));
                half3 muted = lerp(rgb, grey.xxx, _Desaturate) * (half)0.8 + _HatchColor.rgb * (half)0.12;
                half3 invented = lerp(muted, _HatchColor.rgb, line01 * _HatchStrength);
                // A ghost's completed texels are flat _GhostColor, no hatching: the outline says "not seen" on its own.
                invented = _Ghost > 0 ? _GhostColor.rgb : invented;
                // The room's: greyed and dimmed, no lines (see the header).
                invented = _Room > 0 ? lerp(rgb, grey.xxx, _RoomDesaturate) * _RoomUnseen : invented;
                rgb = lerp(rgb, invented, completed);
                half luminance = dot(rgb, half3(0.299, 0.587, 0.114));
                half3 unknown = (lerp(luminance.xxx, rgb, (half)ReconGreyColour) - (half)0.5) * (half)ReconGreyContrast + (half)ReconGreyLevel;
                float wide = w * ReconGreyStripes;
                float stripe = abs(frac(s * ReconGreyStripes) - 0.5) * 2.0;
                half dark = (half)smoothstep(1.0 - ReconGreyStripeShare - wide, 1.0 - ReconGreyStripeShare + wide, stripe);
                dark = lerp(dark, (half)ReconGreyStripeShare, (half)saturate(wide * 2.0 - 0.5));
                rgb = lerp(rgb, unknown * lerp((half)1, (half)ReconGreyStripeDark, dark), _PartGrey);

                float length2 = dot(input.normalWS, input.normalWS);
                float3 n = length2 > 1e-10 ? input.normalWS * rsqrt(length2) : float3(0, 1, 0);
                n = IS_FRONT_VFACE(face, n, -n);
                half lambert = (half)saturate(dot(n, normalize(_LightDir.xyz)));
                half shade = lerp((half)1, _Ambient + ((half)1 - _Ambient) * lambert, _Shade);

                // Edge-on: 1 where the surface turns away from this eye, 0 facing it.
                half facing = (half)abs(dot(n, GetWorldSpaceNormalizeViewDir(input.positionWS)));
                half rim = ((half)1 - facing) * ((half)1 - facing);

                // Changed: the body tinted before shading, so it keeps its light and dark; the rim in full yellow after.
                half pulse = (half)(0.5 + 0.5 * sin(_Time.y * 6.2831853));
                rgb = lerp(rgb, _HighlightColor.rgb, _Highlight * ((half)0.35 + (half)0.3 * pulse));
                rgb *= shade;
                rgb = lerp(rgb, _HighlightColor.rgb, _Highlight * rim);

                // Opaque parts ignore alpha (Blend One Zero). A ghost keeps its seen texels solid; its completed ones are a
                // faint face plus a rim where they turn edge-on (its edge bands are a second material with _Rim 0). Over the
                // right console only a sharpened rim is left (none in front of a control: ReconKeepOut), and in front of a soft box at most the faint share.
                half ghost = saturate(_Ghost + _Rim * rim);
                half alpha = _Ghost > 0 ? lerp((half)1, ghost, completed) : (half)1;
                alpha = rimOnly > 0 ? min(alpha, _Rim * rim * rim) : alpha; // a sharper rim: only the silhouette
                alpha = _Ghost > 0 && faint > 0 ? min(alpha, (half)ReconFaint) : alpha;
                return half4(rgb, alpha);
            }
            ENDHLSL
        }

        Pass
        {
            Name "DepthOnly"
            Tags { "LightMode" = "DepthOnly" }
            Cull [_Cull]
            ZWrite On
            ColorMask R

            HLSLPROGRAM
            #pragma vertex DepthVert
            #pragma fragment DepthFrag
            #pragma multi_compile_instancing
            #pragma multi_compile_local_fragment _ RECON_DISSOLVE

            struct Attributes
            {
                float4 positionOS : POSITION;
                UNITY_VERTEX_INPUT_INSTANCE_ID
            };

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                float3 positionWS : TEXCOORD0;
                UNITY_VERTEX_OUTPUT_STEREO
            };

            Varyings DepthVert(Attributes input)
            {
                Varyings output = (Varyings)0;
                UNITY_SETUP_INSTANCE_ID(input);
                UNITY_INITIALIZE_VERTEX_OUTPUT_STEREO(output);
                output.positionWS = TransformObjectToWorld(input.positionOS.xyz);
                output.positionCS = TransformWorldToHClip(output.positionWS);
                return output;
            }

            half4 DepthFrag(Varyings input) : SV_Target
            {
                UNITY_SETUP_STEREO_EYE_INDEX_POST_VERTEX(input);
                ReconDissolveClip(input.positionCS.xy);
                half faint = max(ReconKeepOut(input.positionWS), ReconRoomLimits(input.positionWS, input.positionCS.xy));
                half rimOnly = ReconGhostLimits(input.positionWS);
                if (faint > 0) clip(_Ghost > 0 ? -1 : ReconFaint - ReconFaintDither(input.positionCS.xy));
                if (rimOnly > 0) clip(-1);
                return 0;
            }
            ENDHLSL
        }
    }
    FallBack Off
}
