#pragma once

#include <core/gfx/texture2D.h>
#include <core/system/types.h>

// Note: The destructor does not release anything, call Destroy while the OpenGL context is alive
class Framebuffer
{
public:
	bool Create( rect size );
	void Destroy();
	bool Resize( rect size );

	void        Bind() const;
	static void Unbind();

	void BlitToWindow( rect canvas ) const;

	u32  GetColorTexture() const { return m_Color.GetId(); }
	rect GetSize() const { return m_Color.GetSize(); }

private:
	u32       m_Framebuffer = 0;
	Texture2D m_Color;
	Texture2D m_Depth;
};
