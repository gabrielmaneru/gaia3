#pragma once

#include <core/gfx/framebuffer.h>
#include <core/gfx/renderer/drawList.h>
#include <core/gfx/renderer/pickBuffer.h>
#include <core/gfx/renderer/rendererTypes.h>
#include <core/gfx/renderer/shadowMap.h>
#include <core/gfx/shader.h>
#include <core/gfx/texture2D.h>
#include <core/math/geometry/raycast.h>
#include <core/math/spatial/dynamicBvh.h>
#include <core/platform/window.h>
#include <core/system/resourceRef.h>
#include <core/system/types.h>

#include <vector>

// Note: How many renderables each pass drew and how many its frustum culled, last frame
struct CullStats
{
	u32 drawn        = 0;
	u32 culled       = 0;
	u32 shadowDrawn  = 0;
	u32 shadowCulled = 0;
};

// Note: The renderable a ray hit first, and where. triangle counts like a PickResult's
struct SceneRayHit
{
	const Renderable* renderable = nullptr;
	u32               triangle   = 0;
	RayHit            hit;
};

class Renderer
{
public:
	bool Init( ProcAddressFn procAddressLoaderFn, rect canvas );
	void Render( rect renderSize );
	void PresentToWindow( rect canvas ) const;

	void Shutdown();

	// Note: The shaders it needs for itself, for the app to resolve once the ResourceManager has started. Without the one for shadows it
	// draws none
	void GetReferences( std::vector<ResourceRefBase*>& outReferences );

	// Note: Those only an editor needs. Without the one for picking, clicks pick nothing
	void Editor_GetReferences( std::vector<ResourceRefBase*>& outReferences );

	// Note: They aren't kept alive, so each has to unregister before it is gone. Shutdown leaves it empty
	void RegisterRenderable( Renderable& renderable );
	void UnregisterRenderable( Renderable& renderable );
	void RegisterCamera( RenderCamera& camera );
	void UnregisterCamera( RenderCamera& camera );
	void RegisterLight( RenderLight& light );
	void UnregisterLight( RenderLight& light );

	const Framebuffer& GetRenderTarget() const { return m_RenderTarget; }

	// Todo: One camera only, until a camera can select a render target
	const RenderCamera* GetCamera() const { return m_Cameras.empty() ? nullptr : m_Cameras[0]; }

	const std::vector<RenderLight*>& GetLights() const { return m_Lights; }

	// Note: The first kMaxLights of them
	std::vector<LightParameters> GatherLights();

	DrawMode GetDrawMode() const { return m_DrawMode; }
	void     SetDrawMode( DrawMode mode ) { m_DrawMode = mode; }
	bool     IsAlphaTestEnabled() const { return m_bAlphaTest; }
	void     SetAlphaTestEnabled( bool bEnabled ) { m_bAlphaTest = bEnabled; }

	// Note: Off draws every renderable in every pass, to compare
	bool IsCullingEnabled() const { return m_bCulling; }
	void SetCullingEnabled( bool bEnabled ) { m_bCulling = bEnabled; }

	const ShadowSettings& GetShadowSettings() const { return m_ShadowSettings; }
	void                  SetShadowSettings( const ShadowSettings& settings ) { m_ShadowSettings = settings; }

	// Note: -1 when none
	static int FindShadowLight( const std::vector<LightParameters>& lights );

	// Note: Only for comparing, it isn't kept alive
	const RenderLight* GetShadowCaster() const { return m_ShadowCaster; }
	u32                GetShadowMapTexture() const { return m_ShadowMap.GetDepthTexture(); }

	// Note: Each renderable's leaf follows its bounds. An empty box leaves it out of the tree, never culled. Render
	// calls it after PrepareDraw
	void UpdateTree();

	// Note: Those the frustum doesn't cull, in no order, with the tree as last updated, the DrawList sorts what is drawn.
	// outCulled is how many were left out
	void GatherVisible( const Frustum& frustum, std::vector<const Renderable*>& outVisible, u32& outCulled ) const;

	// Note: Null for a handle no renderable holds
	Renderable* GetRenderable( u32 handle ) const { return handle < m_Renderables.size() ? m_Renderables[handle] : nullptr; }
	u32         GetRenderableCount() const { return m_RenderableCount; }

	// Note: On the CPU, through the tree as last updated, then each renderable's own RaycastWorld. Unlike Editor_Pick it needs no
	// draw, but tests skinned models as built
	bool RaycastWorld( const Ray& ray, float maxDistance, SceneRayHit& outHit ) const;

	const CullStats& Editor_GetCullStats() const { return m_Editor_CullStats; }

	// Note: Last frame's DrawList, how each pass drew
	const DrawPassStats& Editor_GetDrawStats( DrawPass pass ) const { return m_Editor_DrawStats[static_cast<u32>( pass )]; }

	// Note: Draws the scene again into the pick pass, so it is meant for clicks rather than every frame
	PickResult Editor_Pick( Vec2 pixel, int radius );

private:
	// Note: Fills the context's shadow values and the frustum the light sees. False without a shadow this frame, then
	// shadowLight stays -1
	bool PrepareShadow( DrawContext& context, Frustum& outFrustum );

	// Note: Culls for the camera, and the light when shadowFrustum isn't null, then gathers and sorts what they see
	void BuildDrawList( const DrawContext& context, const Frustum* shadowFrustum, DrawList& outList );

	void DrawShadowPass( DrawContext& context, const DrawList& list );

	// Note: The pass's buckets in order
	static void DrawQueues( DrawContext& context, const DrawList& list, DrawPass pass );

	Framebuffer m_RenderTarget;
	DrawMode    m_DrawMode   = DrawMode::Lit;
	bool        m_bAlphaTest = true;

	ShadowSettings      m_ShadowSettings;
	ShadowMap           m_ShadowMap;
	ResourceRef<Shader> m_ShadowShader{ "shadow" };

	// Note: Bound in frames without a shadow
	Texture2D m_NoShadowMap;

	PickBuffer          m_Editor_PickBuffer;
	ResourceRef<Shader> m_Editor_PickShader{ "pick" };

	// Note: Of the last frame
	CullStats     m_Editor_CullStats;
	DrawPassStats m_Editor_DrawStats[static_cast<u32>( DrawPass::Count )];

	const RenderLight* m_ShadowCaster = nullptr;

	// Note: Indexed by handle. An unregistered renderable leaves its slot null, and the next to register takes it,
	// so the others' handles never change
	std::vector<Renderable*> m_Renderables;
	std::vector<u32>         m_FreeHandles;
	u32                      m_RenderableCount = 0;

	DynamicBvh m_RenderableTree;
	bool       m_bCulling = true;

	std::vector<RenderCamera*> m_Cameras;
	std::vector<RenderLight*>  m_Lights;

	bool m_bWarnedLightLimit = false;
};
