// Note: Writes which object and which of its triangles cover each pixel, for picking with the mouse. Cut-out materials
// drop their see-through pixels like in shaders/shadow.glsl, so a click goes through a leaf's holes

#type vertex
#version 460 core

// Note: Must match the attribute locations and the pose binding in gfx/model.cpp
layout( location = 0 ) in vec3 aPosition;
layout( location = 2 ) in vec2 aUV;

// Note: An animated model's vertices each follow up to four matrices of the pose, weighed, when u_Posed is on, as in
// shaders/default.glsl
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
uniform mat4 u_ViewProjection;

out vec2 vUV;

void main()
{
	vUV         = aUV;
	gl_Position = u_ViewProjection * u_Model * GetPoseMatrix() * vec4( aPosition, 1.0 );
}

#type fragment
#version 460 core

in vec2 vUV;

// Note: u_ObjectId is the renderer's number for the object, 0 is left for nothing. gl_PrimitiveID counts the
// triangles of one draw from 0, u_FirstTriangle is where that draw starts in the whole model
uniform uint u_ObjectId;
uniform uint u_FirstTriangle;

uniform bool      u_UseTexture;
uniform sampler2D u_Texture;

uniform bool      u_AlphaTest;
uniform bool      u_UseOpacityTexture;
uniform bool      u_OpacityFromAlpha;
uniform sampler2D u_OpacityTexture;

layout( location = 0 ) out uvec2 PickId;

void main()
{
	if( u_AlphaTest )
	{
		float opacity = u_UseTexture ? texture( u_Texture, vUV ).a : 1.0;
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

	PickId = uvec2( u_ObjectId, u_FirstTriangle + uint( gl_PrimitiveID ) );
}
