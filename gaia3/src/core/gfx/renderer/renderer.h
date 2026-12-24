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

// How many renderables each pass drew in the last frame, and how many its frustum culled
struct CullStats
{
	u32 drawn        = 0;
	u32 culled       = 0;
	u32 shadowDrawn  = 0;
	u32 shadowCulled = 0;
};

// The first renderable that a ray hits, and where. triangle counts like in PickResult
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

	// Note: The shaders that the renderer uses, for the app to find once the ResourceManager starts. Without the shadow one there are no shadows
	void GetReferences( std::vector<ResourceRefBase*>& outReferences );

	// Note: The shaders that only an editor needs. Without the pick one, clicks select nothing
	void Editor_GetReferences( std::vector<ResourceRefBase*>& outReferences );

	// Note: The renderer doesn't own them, so each one has to unregister before it is destroyed. After Shutdown none are left
	void RegisterRenderable( Renderable& renderable );
	void UnregisterRenderable( Renderable& renderable );
	void RegisterCamera( RenderCamera& camera );
	void UnregisterCamera( RenderCamera& camera );
	void RegisterLight( RenderLight& light );
	void UnregisterLight( RenderLight& light );

	const Framebuffer& GetRenderTarget() const { return m_RenderTarget; }

	// Todo: Only the first camera is used, as cameras can't select a render target
	const RenderCamera* GetCamera() const { return m_Cameras.empty() ? nullptr : m_Cameras[0]; }

	const std::vector<RenderLight*>& GetLights() const { return m_Lights; }

	// Note: At most kMaxLights
	std::vector<LightParameters> GatherLights();

	DrawMode GetDrawMode() const { return m_DrawMode; }
	void     SetDrawMode( DrawMode mode ) { m_DrawMode = mode; }
	bool     IsAlphaTestEnabled() const { return m_bAlphaTest; }
	void     SetAlphaTestEnabled( bool bEnabled ) { m_bAlphaTest = bEnabled; }

	// Note: When it is off, every pass draws every renderable, to compare
	bool IsCullingEnabled() const { return m_bCulling; }
	void SetCullingEnabled( bool bEnabled ) { m_bCulling = bEnabled; }

	const ShadowSettings& GetShadowSettings() const { return m_ShadowSettings; }
	void                  SetShadowSettings( const ShadowSettings& settings ) { m_ShadowSettings = settings; }

	// Note: The index of the light, or -1 when none casts shadows
	static int FindShadowLight( const std::vector<LightParameters>& lights );

	// Note: Only for comparing pointers, as the light may not exist anymore
	const RenderLight* GetShadowCaster() const { return m_ShadowCaster; }
	u32                GetShadowMapTexture() const { return m_ShadowMap.GetDepthTexture(); }

	// Note: Updates the bounds of every renderable in the tree. Those with an empty box are out of the tree and never culled. Render calls it
	// after PrepareDraw
	void UpdateTree();

	// Note: The renderables that the frustum doesn't cull, in any order. outCulled is how many it did. Uses the tree of the last update
	void GatherVisible( const Frustum& frustum, std::vector<const Renderable*>& outVisible, u32& outCulled ) const;

	// Note: Null when no renderable has that handle
	Renderable* GetRenderable( u32 handle ) const { return handle < m_Renderables.size() ? m_Renderables[handle] : nullptr; }
	u32         GetRenderableCount() const { return m_RenderableCount; }

	// Note: Works on the CPU, with the tree of the last update and then RaycastWorld of each renderable. Unlike Editor_Pick it doesn't draw, but
	// it tests skinned models without their pose
	bool RaycastWorld( const Ray& ray, float maxDistance, SceneRayHit& outHit ) const;

	const CullStats& Editor_GetCullStats() const { return m_Editor_CullStats; }

	// Note: How each pass drew in the last frame
	const DrawPassStats& Editor_GetDrawStats( DrawPass pass ) const { return m_Editor_DrawStats[static_cast<u32>( pass )]; }

	// Note: Draws the scene again into the pick pass, so use it for clicks and not every frame
	PickResult Editor_Pick( Vec2 pixel, int radius );

private:
	// Note: Sets the shadow values of the context, and the frustum that the light sees. Returns false when there is no shadow in this frame, and
	// shadowLight is -1
	bool PrepareShadow( DrawContext& context, Frustum& outFrustum );

	// Note: Culls for the camera, and for the light when shadowFrustum isn't null. Then gathers and sorts what they see
	void BuildDrawList( const DrawContext& context, const Frustum* shadowFrustum, DrawList& outList );

	void DrawShadowPass( DrawContext& context, const DrawList& list );

	// Note: Draws the buckets of the pass in order
	static void DrawQueues( DrawContext& context, const DrawList& list, DrawPass pass );

	Framebuffer m_RenderTarget;
	DrawMode    m_DrawMode   = DrawMode::Lit;
	bool        m_bAlphaTest = true;

	ShadowSettings      m_ShadowSettings;
	ShadowMap           m_ShadowMap;
	ResourceRef<Shader> m_ShadowShader{ "shadow" };

	// Note: Used in frames without a shadow
	Texture2D m_NoShadowMap;

	PickBuffer          m_Editor_PickBuffer;
	ResourceRef<Shader> m_Editor_PickShader{ "pick" };

	// Note: From the last frame
	CullStats     m_Editor_CullStats;
	DrawPassStats m_Editor_DrawStats[static_cast<u32>( DrawPass::Count )];

	const RenderLight* m_ShadowCaster = nullptr;

	// Note: The index is the handle. An unregistered renderable leaves a null for the next one to use, so handles never change
	std::vector<Renderable*> m_Renderables;
	std::vector<u32>         m_FreeHandles;
	u32                      m_RenderableCount = 0;

	DynamicBvh m_RenderableTree;
	bool       m_bCulling = true;

	std::vector<RenderCamera*> m_Cameras;
	std::vector<RenderLight*>  m_Lights;

	bool m_bWarnedLightLimit = false;
};
