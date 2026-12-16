// The scene scan's look on the headset (docs/recon-scan-format.md, "Tags, and how the headset draws them"; ReconSceneMeshes).
// Unlit cost class: one texture sample, one dot product, no lights, no shadows, no fog. Shading from the file's own normals
// against a fixed light direction, with an ambient floor, so a scanned box reads as a box and not as a flat slab. _Shade 0
// draws a part flat, for parts the file marks unlit. Double-sided by default: a back face is shaded with its normal turned
// toward the viewer.
//
// Completed texels (decision 8: colour the scan invented) are never drawn as measured. The texture's alpha carries the
// completion (1 = a camera saw it, 0 = completed; ReconSceneMeshes writes it from the completion PNG), and such texels are
// drawn muted with fine violet hatching in world space, so they read as "not seen" without a flat violet wash over the
// table. _CompletedAll marks a whole part completed (a completed part without a completion PNG).
//
// Ghost (_Ghost > 0): a part whose colour is almost all invented is drawn see-through (alpha blended, no depth write, back
// faces culled), so a big completed shape never hides the console or the arm. The material's blend, depth write and queue
// are set by ReconSceneMeshes.
//
// Crossfade: with RECON_DISSOLVE, a screen-space dither keeps a _Dissolve share of the pixels. A scan fading in uses side 0
// and the one fading out side 1 with the complementary share, so each pixel draws exactly one of the two: no blending, no
// sorting, depth stays right. _Highlight pulses a part in the "changed" yellow.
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
        _HatchColor ("Completed hatching", Color) = (0.56, 0.36, 0.96, 1)
        _HatchPeriod ("Hatching period (m)", Float) = 0.03
        _HatchWidth ("Hatching line share", Range(0, 1)) = 0.3
        _Desaturate ("Completed colour desaturation", Range(0, 1)) = 0.7
        _Ghost ("Ghost alpha for completed texels (0 = opaque part)", Range(0, 1)) = 0
        _Dissolve ("Dissolve share shown", Range(0, 1)) = 1
        _DissolveSide ("Dissolve side (0 fading in, 1 fading out)", Float) = 0
        _Highlight ("Changed highlight", Range(0, 1)) = 0
        _HighlightColor ("Changed colour", Color) = (1, 0.84, 0.2, 1)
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
            float _HatchPeriod;
            half _HatchWidth;
            half _Desaturate;
            half _Ghost;
            half _Dissolve;
            half _DissolveSide;
            half _Highlight;
            half4 _HighlightColor;
            half _Cull;
            half _SrcBlend;
            half _DstBlend;
            half _ZWrite;
        CBUFFER_END

        // Interleaved gradient noise (Jimenez 2014): a dither in [0, 1) per pixel with no texture.
        float ReconDither(float2 pixel)
        {
            return frac(52.9829189 * frac(dot(pixel, float2(0.06711056, 0.00583715))));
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
                return output;
            }

            half4 Frag(Varyings input, FRONT_FACE_TYPE face : FRONT_FACE_SEMANTIC) : SV_Target
            {
                UNITY_SETUP_STEREO_EYE_INDEX_POST_VERTEX(input);
                ReconDissolveClip(input.positionCS.xy);

                half4 texel = SAMPLE_TEXTURE2D(_BaseMap, sampler_BaseMap, input.uv);
                half3 rgb = texel.rgb * _BaseColor.rgb;
                half completed = max(_CompletedAll, saturate((half)1 - texel.a));

                // Completed: muted colour under thin violet lines, diagonal in world space, anti-aliased and faded to their
                // average where they get finer than a pixel.
                float s = (input.positionWS.x + input.positionWS.y + input.positionWS.z) / _HatchPeriod;
                float w = max(fwidth(s), 1e-4);
                float d = abs(frac(s) - 0.5) * 2.0; // 0 mid-period, 1 at the line
                half line01 = (half)smoothstep(1.0 - _HatchWidth - w, 1.0 - _HatchWidth + w, d);
                line01 = lerp(line01, _HatchWidth, (half)saturate(w * 2.0 - 0.5));
                half grey = dot(rgb, half3(0.299, 0.587, 0.114));
                half3 muted = lerp(rgb, grey.xxx, _Desaturate) * (half)0.8 + _HatchColor.rgb * (half)0.12;
                half3 invented = lerp(muted, _HatchColor.rgb, line01 * (half)0.8);
                rgb = lerp(rgb, invented, completed);

                float length2 = dot(input.normalWS, input.normalWS);
                float3 n = length2 > 1e-10 ? input.normalWS * rsqrt(length2) : float3(0, 1, 0);
                n = IS_FRONT_VFACE(face, n, -n);
                half lambert = (half)saturate(dot(n, normalize(_LightDir.xyz)));
                half shade = lerp((half)1, _Ambient + ((half)1 - _Ambient) * lambert, _Shade);
                rgb *= shade;

                half pulse = (half)(0.5 + 0.5 * sin(_Time.y * 5.0));
                rgb = lerp(rgb, _HighlightColor.rgb, _Highlight * ((half)0.3 + (half)0.3 * pulse));

                // Opaque parts ignore alpha (Blend One Zero). A ghost keeps its seen texels solid and its completed ones
                // see-through, the lines a little more solid than the gaps.
                half ghost = lerp(_Ghost, saturate(_Ghost + (half)0.15), line01);
                half alpha = _Ghost > 0 ? lerp((half)1, ghost, completed) : (half)1;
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
                UNITY_VERTEX_OUTPUT_STEREO
            };

            Varyings DepthVert(Attributes input)
            {
                Varyings output = (Varyings)0;
                UNITY_SETUP_INSTANCE_ID(input);
                UNITY_INITIALIZE_VERTEX_OUTPUT_STEREO(output);
                output.positionCS = TransformObjectToHClip(input.positionOS.xyz);
                return output;
            }

            half4 DepthFrag(Varyings input) : SV_Target
            {
                UNITY_SETUP_STEREO_EYE_INDEX_POST_VERTEX(input);
                ReconDissolveClip(input.positionCS.xy);
                return 0;
            }
            ENDHLSL
        }
    }
    FallBack Off
}
