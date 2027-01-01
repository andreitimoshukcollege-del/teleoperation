// The twin's see-through arms on the headset (docs/adr/0018, docs/adr/0041): the commanded arm as a ghost, the robot's as last measured
// faint. A flat colour, alpha blended, no depth write, back faces culled: what URP's Unlit draws, with one difference.
//
// An arm that agrees with the solid one has its surfaces exactly in the solid one's, and the depth test then picks per pixel, and
// differently in every frame, which of the two is seen: patches that flicker, for most of the time a robot follows well. So the
// see-through arm is tested _PushBack metres farther from the eye than it is drawn. Where it agrees with the solid arm within that, the
// solid arm covers it, all of it and always; where it is farther off, late or commanded ahead, it stands beside or before the solid arm
// as before. Only the depth is moved, along the eye's own ray, so the outline on the screen is where the arm is, in both eyes.
Shader "Teleop/TwinArm"
{
    Properties
    {
        _BaseColor ("Colour", Color) = (1, 1, 1, 0.3)
        _PushBack ("Tested this much farther from the eye (m)", Range(0, 0.05)) = 0.01
    }

    SubShader
    {
        Tags { "RenderType" = "Transparent" "Queue" = "Transparent" "RenderPipeline" = "UniversalPipeline" "IgnoreProjector" = "True" }

        Pass
        {
            Name "TwinArm"
            Tags { "LightMode" = "UniversalForward" }
            Cull Back
            ZWrite Off
            Blend SrcAlpha OneMinusSrcAlpha, One OneMinusSrcAlpha

            HLSLPROGRAM
            #pragma vertex Vert
            #pragma fragment Frag
            #pragma multi_compile_instancing
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

            CBUFFER_START(UnityPerMaterial)
                half4 _BaseColor;
                float _PushBack;
            CBUFFER_END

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

            Varyings Vert(Attributes input)
            {
                Varyings output = (Varyings)0;
                UNITY_SETUP_INSTANCE_ID(input);
                UNITY_INITIALIZE_VERTEX_OUTPUT_STEREO(output);
                float3 positionWS = TransformObjectToWorld(input.positionOS.xyz);
                float4 drawn = TransformWorldToHClip(positionWS);
                float4 tested = TransformWorldToHClip(positionWS + normalize(positionWS - GetCameraPositionWS()) * _PushBack);
                drawn.z = tested.z / max(tested.w, 1e-4) * drawn.w;
                output.positionCS = drawn;
                return output;
            }

            half4 Frag(Varyings input) : SV_Target
            {
                UNITY_SETUP_STEREO_EYE_INDEX_POST_VERTEX(input);
                return _BaseColor;
            }
            ENDHLSL
        }
    }
    FallBack Off
}
