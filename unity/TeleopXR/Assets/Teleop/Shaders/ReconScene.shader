// The scene scan's look on the headset (docs/recon-scan-format.md, "Tags, and how the headset draws them"; ReconSceneMeshes).
// Unlit cost class: one texture sample, one dot product, no lights, no shadows, no fog. Shading from the file's own normals
// against a fixed light direction, with an ambient floor, so a scanned box reads as a box and not as a flat slab; measured and
// completed parts alike (the completion tint is in the texture already). _Shade 0 draws a part flat, for parts the file marks
// unlit. Double-sided: a back face is shaded with its normal turned toward the viewer.
// Kept in the player by the template material the scene's ReconSceneBridge references (ReconSceneUnlit.mat).
Shader "Teleop/ReconScene"
{
    Properties
    {
        _BaseMap ("Colour", 2D) = "white" {}
        _BaseColor ("Tint", Color) = (1, 1, 1, 1)
        _Shade ("Normal shading (0 flat, 1 shaded)", Range(0, 1)) = 1
        _LightDir ("Toward the light (world)", Vector) = (-0.5, 0.8, -0.3, 0)
        _Ambient ("Ambient floor", Range(0, 1)) = 0.55
        [Enum(UnityEngine.Rendering.CullMode)] _Cull ("Cull", Float) = 0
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
            half _Cull;
        CBUFFER_END
        ENDHLSL

        Pass
        {
            Name "ReconScene"
            Tags { "LightMode" = "UniversalForward" }
            Cull [_Cull]
            ZWrite On

            HLSLPROGRAM
            #pragma vertex Vert
            #pragma fragment Frag
            #pragma multi_compile_instancing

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
                UNITY_VERTEX_OUTPUT_STEREO
            };

            Varyings Vert(Attributes input)
            {
                Varyings output = (Varyings)0;
                UNITY_SETUP_INSTANCE_ID(input);
                UNITY_INITIALIZE_VERTEX_OUTPUT_STEREO(output);
                output.positionCS = TransformObjectToHClip(input.positionOS.xyz);
                output.uv = TRANSFORM_TEX(input.uv, _BaseMap);
                output.normalWS = TransformObjectToWorldNormal(input.normalOS, false);
                return output;
            }

            half4 Frag(Varyings input, FRONT_FACE_TYPE face : FRONT_FACE_SEMANTIC) : SV_Target
            {
                UNITY_SETUP_STEREO_EYE_INDEX_POST_VERTEX(input);
                half4 colour = SAMPLE_TEXTURE2D(_BaseMap, sampler_BaseMap, input.uv) * _BaseColor;
                float length2 = dot(input.normalWS, input.normalWS);
                float3 n = length2 > 1e-10 ? input.normalWS * rsqrt(length2) : float3(0, 1, 0);
                n = IS_FRONT_VFACE(face, n, -n);
                half lambert = (half)saturate(dot(n, normalize(_LightDir.xyz)));
                half shade = lerp((half)1, _Ambient + ((half)1 - _Ambient) * lambert, _Shade);
                return half4(colour.rgb * shade, (half)1);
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
                return 0;
            }
            ENDHLSL
        }
    }
    FallBack Off
}
