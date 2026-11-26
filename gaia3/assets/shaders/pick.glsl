// Note: Writes which object and which of its triangles cover each pixel, for picking with the mouse. Cut-out materials
// drop their see-through pixels like in shaders/shadow.glsl, so a click goes through a leaf's holes

#type vertex
#version 460 core

// Note: Must match the attribute locations in gfx/model.cpp
layout( location = 0 ) in vec3 aPosition;
layout( location = 2 ) in vec2 aUV;

uniform mat4 u_Model;
uniform mat4 u_ViewProjection;

out vec2 vUV;

void main()
{
	vUV         = aUV;
	gl_Position = u_ViewProjection * u_Model * vec4( aPosition, 1.0 );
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
