#pragma once

#include <core/types.h>
#include <gfx/framebuffer.h>
#include <gfx/pickBuffer.h>
#include <gfx/rendererTypes.h>
#include <gfx/shadowMap.h>
#include <gfx/texture2D.h>
#include <platform/window.h>

class Renderer
{
public:
	bool Init( ProcAddressFn procAddressLoader, rect canvas );
	void Update( rect renderSize );
	void PresentToWindow( rect canvas ) const;
	void Shutdown();

	const Framebuffer& GetRenderTarget() const { return m_RenderTarget; }

	// Note: Supports 0 or 1 cameras, extra ones are ignored until the camera component can select a render target
	const RenderCamera* GetCamera() const { return m_Cameras.empty() ? nullptr : m_Cameras[0]; }

	const std::vector<RenderLight*>& GetLights() const { return m_Lights; }

	// Note: The lights handed to every draw, the first kMaxLights of them
	std::vector<LightParameters> GatherLights();

	DrawMode GetDrawMode() const { return m_DrawMode; }
	void     SetDrawMode( DrawMode mode ) { m_DrawMode = mode; }

	const ShadowSettings& GetShadowSettings() const { return m_ShadowSettings; }
	void                  SetShadowSettings( const ShadowSettings& settings ) { m_ShadowSettings = settings; }

	// Note: The index of the light that gets the shadow map, the first directional one that casts shadows, or -1
	static int FindShadowLight( const std::vector<LightParameters>& lights );

	// Note: The light the shadow map was drawn for this frame, null when none was. Only for comparing, it isn't kept
	// alive
	const RenderLight* GetShadowCaster() const { return m_ShadowCaster; }
	u32                GetShadowMapTexture() const { return m_ShadowMap.GetDepthTexture(); }

	// Note: Works with every draw mode, so the cards' normals can be seen too
	bool IsAlphaTestEnabled() const { return m_bAlphaTest; }
	void SetAlphaTestEnabled( bool bEnabled ) { m_bAlphaTest = bEnabled; }

	// Note: What covers a pixel of the render target, counted from its top left, seen through the camera of the last
	// frame. The scene is drawn again into the pick pass for this, so it is meant for clicks rather than every frame.
	// Within radius pixels, the hit nearest the pixel wins, so thin things are easier to click
	PickResult Pick( Vec2 pixel, int radius );

private:
	// Note: Draws the sun's shadow map and fills in context's shadow values, or leaves shadowLight at -1
	void DrawShadowMap( DrawContext& context );

	Framebuffer m_RenderTarget;
	DrawMode    m_DrawMode   = DrawMode::Lit;
	bool        m_bAlphaTest = true;

	ShadowSettings m_ShadowSettings;
	ShadowMap          m_ShadowMap;

	// Note: 1x1, bound in frames without a shadow
	Texture2D m_NoShadowMap;

	PickBuffer     m_PickBuffer;
	shared<Shader> m_PickShader;
	bool           m_bReportedPickShader = false;
	const RenderLight* m_ShadowCaster = nullptr;
	shared<Shader>     m_ShadowShader;
	bool           m_bReportedShadowShader = false;

	std::vector<Renderable*>   m_Renderables;
	std::vector<RenderCamera*> m_Cameras;
	std::vector<RenderLight*>  m_Lights;

	bool m_bWarnedLightLimit = false;

	friend class Renderable;
	friend class RenderCamera;
	friend class RenderLight;
};
