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
	bool Init( ProcAddressFn procAddressLoaderFn, rect canvas );
	void Render( rect renderSize );
	void PresentToWindow( rect canvas ) const;
	void Shutdown();

	const Framebuffer& GetRenderTarget() const { return m_RenderTarget; }

	// Todo: One camera only, until a camera can select a render target
	const RenderCamera* GetCamera() const { return m_Cameras.empty() ? nullptr : m_Cameras[0]; }

	const std::vector<RenderLight*>& GetLights() const { return m_Lights; }

	// Note: The first kMaxLights of them
	std::vector<LightParameters> GatherLights();

	DrawMode GetDrawMode() const { return m_DrawMode; }
	void     SetDrawMode( DrawMode mode ) { m_DrawMode = mode; }

	const ShadowSettings& GetShadowSettings() const { return m_ShadowSettings; }
	void                  SetShadowSettings( const ShadowSettings& settings ) { m_ShadowSettings = settings; }

	// Note: -1 when none
	static int FindShadowLight( const std::vector<LightParameters>& lights );

	// Note: Only for comparing, it isn't kept alive
	const RenderLight* GetShadowCaster() const { return m_ShadowCaster; }
	u32                GetShadowMapTexture() const { return m_ShadowMap.GetDepthTexture(); }

	bool IsAlphaTestEnabled() const { return m_bAlphaTest; }
	void SetAlphaTestEnabled( bool bEnabled ) { m_bAlphaTest = bEnabled; }

	// Note: Draws the scene again into the pick pass, so it is meant for clicks rather than every frame
	PickResult Pick( Vec2 pixel, int radius );

private:
	// Note: shadowLight stays -1 without one
	void DrawShadowMap( DrawContext& context );

	Framebuffer m_RenderTarget;
	DrawMode    m_DrawMode   = DrawMode::Lit;
	bool        m_bAlphaTest = true;

	ShadowSettings m_ShadowSettings;
	ShadowMap      m_ShadowMap;

	// Note: Bound in frames without a shadow
	Texture2D m_NoShadowMap;

	PickBuffer         m_PickBuffer;
	shared<Shader>     m_PickShader;
	bool               m_bReportedPickShader = false;
	const RenderLight* m_ShadowCaster        = nullptr;
	shared<Shader>     m_ShadowShader;
	bool               m_bReportedShadowShader = false;

	std::vector<Renderable*>   m_Renderables;
	std::vector<RenderCamera*> m_Cameras;
	std::vector<RenderLight*>  m_Lights;

	bool m_bWarnedLightLimit = false;

	friend class Renderable;
	friend class RenderCamera;
	friend class RenderLight;
};
