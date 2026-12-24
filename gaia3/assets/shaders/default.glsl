// Draws a surface with the scene's lights and the sun's shadow, using metallic-roughness PBR. It works in linear color and then tone maps

#type vertex
#version 460 core

layout( location = 0 ) in vec3 aPosition;
layout( location = 1 ) in vec3 aNormal;
layout( location = 2 ) in vec2 aUV;
layout( location = 3 ) in vec4 aTangent;

// Note: Must match the attribute locations in core/gfx/meshBuffers.cpp and the pose binding in core/gfx/poseBuffer.cpp
layout( location = 4 ) in uvec4 aBoneIndices;
layout( location = 5 ) in vec4  aBoneWeights;

layout( std430, binding = 0 ) readonly buffer Pose
{
	mat4 u_PoseMatrices[];
};

uniform bool u_Posed;

mat4 GetPoseMatrix()
{
	if( !u_Posed )
	{
		return mat4( 1.0 );
	}

	return u_PoseMatrices[aBoneIndices.x] * aBoneWeights.x + u_PoseMatrices[aBoneIndices.y] * aBoneWeights.y +
	       u_PoseMatrices[aBoneIndices.z] * aBoneWeights.z + u_PoseMatrices[aBoneIndices.w] * aBoneWeights.w;
}

uniform mat4 u_Model;
uniform mat4 u_View;
uniform mat4 u_Projection;

out vec3  vWorldPosition;
out vec3  vNormal;
out vec3  vTangent;
out float vBitangentSign;
out vec2  vUV;

void main()
{
	mat4 model         = u_Model * GetPoseMatrix();
	vec4 worldPosition = model * vec4( aPosition, 1.0 );

	vWorldPosition = worldPosition.xyz;
	vNormal        = mat3( model ) * aNormal;
	vTangent       = mat3( model ) * aTangent.xyz;
	vBitangentSign = aTangent.w;
	vUV            = aUV;
	gl_Position    = u_Projection * u_View * worldPosition;
}

#type fragment
#version 460 core

in vec3  vWorldPosition;
in vec3  vNormal;
in vec3  vTangent;
in float vBitangentSign;
in vec2  vUV;

// Note: Must match kMaxLights and LightType in core/gfx/renderer/rendererTypes.h
const int kMaxLights        = 8;
const int kDirectionalLight = 0;
const int kPointLight       = 1;

// Note: Must match DrawMode in core/gfx/renderer/rendererTypes.h
const int kDrawLit       = 0;
const int kDrawNormals   = 1;
const int kDrawShadows   = 2;
const int kDrawRoughness = 3;
const int kDrawMetallic  = 4;
const int kDrawUVs       = 5;
const int kDrawEmissive  = 6;

uniform int u_DrawMode;

// Note: -1 without a shadow
uniform int             u_ShadowLight;
uniform sampler2DShadow u_ShadowMap;
uniform mat4            u_ShadowMatrix;
uniform float           u_ShadowDepthBias;
uniform float           u_ShadowNormalOffset;

// Todo: The ambient light is the same everywhere, without a sky or bounced light
const float kAmbient = 0.02;

uniform vec3 u_CameraPosition;

uniform int   u_LightCount;
uniform int   u_LightType[kMaxLights];
uniform vec3  u_LightColor[kMaxLights];
uniform vec3  u_LightPosition[kMaxLights];
uniform vec3  u_LightDirection[kMaxLights];
uniform float u_LightRange[kMaxLights];

uniform vec3      u_Color;
uniform bool      u_UseTexture;
uniform sampler2D u_Texture;

uniform bool      u_AlphaTest;
uniform bool      u_UseOpacityTexture;
uniform bool      u_OpacityFromAlpha;
uniform sampler2D u_OpacityTexture;

uniform bool      u_UseNormalTexture;
uniform sampler2D u_NormalTexture;

uniform float     u_Roughness;
uniform bool      u_UseRoughnessTexture;
uniform sampler2D u_RoughnessTexture;
uniform float     u_Metallic;
uniform bool      u_UseMetallicTexture;
uniform sampler2D u_MetallicTexture;

uniform vec3      u_EmissiveColor;
uniform bool      u_UseEmissiveTexture;
uniform sampler2D u_EmissiveTexture;

out vec4 FragColor;

#include "pbr.glsli"

// Note: A 2.2 power is close enough to the exact sRGB curve
vec3 SrgbToLinear( vec3 color )
{
	return pow( color, vec3( 2.2 ) );
}

vec3 LinearToSrgb( vec3 color )
{
	return pow( color, vec3( 1.0 / 2.2 ) );
}

// Note: Krzysztof Narkowicz's fit of the ACES curve
vec3 ToneMap( vec3 color )
{
	return clamp( ( color * ( 2.51 * color + 0.03 ) ) / ( color * ( 2.43 * color + 0.59 ) + 0.14 ), 0.0, 1.0 );
}

// Note: A normal map has x along the tangent, y along the bitangent and z along the normal, stored from 0 to 1 instead of -1 to 1
vec3 GetFrontNormal()
{
	vec3 normal = normalize( vNormal );
	if( !u_UseNormalTexture )
		return normal;

	// Note: Interpolation can tilt the tangent, so it is made perpendicular to the normal again
	vec3 tangent   = normalize( vTangent - normal * dot( normal, vTangent ) );
	vec3 bitangent = cross( normal, tangent ) * vBitangentSign;

	vec3 mapNormal = texture( u_NormalTexture, vUV ).rgb * 2.0 - 1.0;
	return normalize( mat3( tangent, bitangent, normal ) * mapNormal );
}

vec3 GetSurfaceNormal()
{
	vec3 normal = GetFrontNormal();
	return gl_FrontFacing ? normal : -normal;
}

// Note: The position moves along the face's normal, so the surface doesn't shadow itself. 9 samples soften the edge
float GetShadow()
{
	vec3 faceNormal = normalize( vNormal ) * ( gl_FrontFacing ? 1.0 : -1.0 );
	vec4 position   = u_ShadowMatrix * vec4( vWorldPosition + faceNormal * u_ShadowNormalOffset, 1.0 );
	vec3 coords     = position.xyz / position.w * 0.5 + 0.5;

	// Note: There is no shadow outside the shadow map
	if( coords.x < 0.0 || coords.x > 1.0 || coords.y < 0.0 || coords.y > 1.0 || coords.z > 1.0 )
		return 1.0;

	vec2  texelSize = 1.0 / vec2( textureSize( u_ShadowMap, 0 ) );
	float lit       = 0.0;
	for( int x = -1; x <= 1; ++x )
	{
		for( int y = -1; y <= 1; ++y )
		{
			lit += texture( u_ShadowMap, vec3( coords.xy + vec2( x, y ) * texelSize, coords.z - u_ShadowDepthBias ) );
		}
	}
	return lit / 9.0;
}

void main()
{
	vec4 texel  = u_UseTexture ? texture( u_Texture, vUV ) : vec4( 1.0 );
	vec3 albedo = u_Color * SrgbToLinear( texel.rgb );

	// Note: A mask with alpha uses its alpha, and a gray one its red channel
	if( u_AlphaTest )
	{
		float opacity = texel.a;
		if( u_UseOpacityTexture )
		{
			vec4 mask = texture( u_OpacityTexture, vUV );
			opacity   = u_OpacityFromAlpha ? mask.a : mask.r;
		}

		if( opacity < 0.5 )
		{
			discard;
		}
	}

	// Note: Has a checker of 8 by 8 squares per unit of UV. Where the squares look even, the UVs aren't stretched
	if( u_DrawMode == kDrawUVs )
	{
		ivec2 square  = ivec2( floor( vUV * 8.0 ) );
		float checker = ( ( square.x + square.y ) & 1 ) == 0 ? 1.0 : 0.7;
		FragColor     = vec4( vec3( fract( vUV ), 0.0 ) * checker, 1.0 );
		return;
	}

	vec3 normal = GetSurfaceNormal();

	if( u_DrawMode == kDrawNormals )
	{
		FragColor = vec4( normal * 0.5 + 0.5, 1.0 );
		return;
	}

	float shadow = u_ShadowLight >= 0 ? GetShadow() : 1.0;
	if( u_DrawMode == kDrawShadows )
	{
		FragColor = vec4( vec3( shadow ), 1.0 );
		return;
	}

	// Note: These textures have values and not colors, so they aren't converted from sRGB
	float roughness = u_Roughness * ( u_UseRoughnessTexture ? texture( u_RoughnessTexture, vUV ).r : 1.0 );
	float metallic  = u_Metallic * ( u_UseMetallicTexture ? texture( u_MetallicTexture, vUV ).r : 1.0 );
	if( u_DrawMode == kDrawRoughness )
	{
		FragColor = vec4( vec3( roughness ), 1.0 );
		return;
	}
	if( u_DrawMode == kDrawMetallic )
	{
		FragColor = vec4( vec3( metallic ), 1.0 );
		return;
	}

	// Note: Added after the lights, so shadows and darkness don't change it
	vec3 emission = u_EmissiveColor * ( u_UseEmissiveTexture ? SrgbToLinear( texture( u_EmissiveTexture, vUV ).rgb ) : vec3( 1.0 ) );
	if( u_DrawMode == kDrawEmissive )
	{
		FragColor = vec4( LinearToSrgb( clamp( emission, 0.0, 1.0 ) ), 1.0 );
		return;
	}

	vec3 toEye = normalize( u_CameraPosition - vWorldPosition );
	vec3 color = albedo * kAmbient;

	for( int i = 0; i < u_LightCount; ++i )
	{
		vec3  toLight     = -u_LightDirection[i];
		float attenuation = 1.0;

		// Note: Is exactly 0 at the range, so the light ends smoothly
		if( u_LightType[i] == kPointLight )
		{
			vec3  offset   = u_LightPosition[i] - vWorldPosition;
			float distance = length( offset );
			float fade     = clamp( 1.0 - pow( distance / max( u_LightRange[i], 0.001 ), 4.0 ), 0.0, 1.0 );

			toLight     = offset / max( distance, 0.0001 );
			attenuation = fade * fade / ( distance * distance + 1.0 );
		}

		// Note: The shadow doesn't change the ambient light
		if( i == u_ShadowLight )
		{
			attenuation *= shadow;
		}

		color += GetPbrLighting( normal, toEye, toLight, albedo, roughness, metallic ) * u_LightColor[i] * attenuation;
	}

	color += emission;
	FragColor = vec4( LinearToSrgb( ToneMap( color ) ), 1.0 );
}
