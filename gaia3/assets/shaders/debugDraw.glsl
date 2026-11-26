// Note: Draws the editor's debug lines and triangles, see editor/debugDraw.h. Each vertex carries its own colour,
// alpha included, which blending uses

#type vertex
#version 460 core

// Note: Must match the attribute locations in editor/debugDraw.cpp
layout( location = 0 ) in vec3 aPosition;
layout( location = 1 ) in vec4 aColor;

uniform mat4 u_ViewProjection;

out vec4 vColor;

void main()
{
	vColor      = aColor;
	gl_Position = u_ViewProjection * vec4( aPosition, 1.0 );
}

#type fragment
#version 460 core

in vec4 vColor;

out vec4 FragColor;

void main()
{
	FragColor = vColor;
}
