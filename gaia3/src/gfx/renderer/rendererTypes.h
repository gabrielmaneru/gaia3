#pragma once

#include <core/types.h>
#include <gfx/color.h>
#include <math/boundingBox.h>
#include <math/matrix.h>
#include <math/vector.h>

#include <vector>

class DrawableWriter;
class Shader;
class Renderable;
enum class DrawPass : u8;
struct Drawable;
struct Ray;
struct RayHit;

// Note: Must match kMaxLights in shaders/default.glsl
constexpr u32 kMaxLights = 8;

// Note: Must match the light types in shaders/default.glsl
enum class LightType : int
{
	Directional = 0,
	Point       = 1
};

// Note: Must match shaders/default.glsl, which describes each mode
enum class DrawMode : int
{
	Lit       = 0,
	Normals   = 1,
	Shadows   = 2,
	Roughness = 3,
	Metallic  = 4,
	UVs       = 5,
	Emissive  = 6
};

// Note: depthBias is in the shadow map's 0..1 depth, normalBias in texels along the surface's normal
struct ShadowSettings
{
	bool  bEnabled   = true;
	u32   mapSize    = 2048;
	float depthBias  = 0.0005f;
	float normalBias = 1.5f;
};

// Note: In world space
struct LightParameters
{
	LightType type = LightType::Point;

	// Note: Already multiplied by its intensity
	Color color = Color::V_White;

	Vec3  position;
	Vec3  direction = Vec3::V_Front;
	float range     = 0.0f;

	// Note: The shadow map covers a box from position, shadowSize across and shadowDepth along the light
	bool  bCastShadows = false;
	float shadowSize   = 0.0f;
	float shadowDepth  = 0.0f;
};

struct DrawContext
{
	Matrix44 model;
	Matrix44 view;
	Matrix44 projection;

	Vec3 cameraPosition;

	std::vector<LightParameters> lights;

	DrawMode drawMode = DrawMode::Lit;

	// Note: When false, cut-out materials draw their whole faces
	bool bAlphaTest = true;

	// Note: -1 without one, shadowMap is then a stand-in that is never sampled
	int      shadowLight = -1;
	Matrix44 shadowMatrix;
	u32      shadowMap          = 0;
	float    shadowDepthBias    = 0.0f;
	float    shadowNormalOffset = 0.0f;

	// Note: The shader the shadow pass draws depth with, set only while it draws
	const Shader* shadowShader = nullptr;
};

// Note: triangle counts in the ModelData the renderable draws
struct PickResult
{
	const Renderable* renderable = nullptr;
	u32               triangle   = 0;
};

class Renderable
{
public:
	// Called once a frame before any pass draws, to build what the draws share, like a skinned model's pose.
	// The draws then only read it
	virtual void PrepareDraw() {}

	// Adds what it draws this frame, one drawable per element, like a model's sub-meshes. Read after PrepareDraw.
	// Renderables that keep the default add nothing to a DrawList
	virtual void GatherDrawables( DrawableWriter& writer ) const {}

	virtual Matrix44 GetModelMatrix() const = 0;

	// Draws one of the drawables it gathered, in the pass. The renderer has bound the drawable's shader and material,
	// context.shadowShader in the shadow pass, so only what is the drawable's own is left, like context.model
	virtual void Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass ) const = 0;

	// In world space, holding everything it draws this frame, read after PrepareDraw. Renderables that keep the
	// default empty box are never culled
	virtual BoundingBox GetWorldBoundingBox() const { return BoundingBox(); }

	// Draws its triangles into the pick pass, see Model::Editor_DrawPick. Renderables that can't be clicked keep the
	// default
	virtual void Editor_DrawPick( const DrawContext& context, const Shader& pickShader ) const {}

	// The nearest of its triangles the ray hits within maxDistance, all in world space. outTriangle counts like a
	// PickResult's. Renderables that can't be hit keep the default
	virtual bool RaycastWorld( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle ) const { return false; }

	static constexpr u32 kNoHandle = ~0u;

	// Note: Its slot in the renderer while registered, kept until it unregisters, kNoHandle otherwise
	u32 GetRenderHandle() const { return m_RenderHandle; }

protected:
	virtual ~Renderable() = default;

	void Register();
	void Unregister();

private:
	u32 m_RenderHandle = kNoHandle;

	// Note: Its leaf in the renderer's tree, kNoHandle while out of it
	u32 m_RenderLeaf = kNoHandle;

	friend class Renderer;
};

class RenderCamera
{
public:
	virtual Matrix44 GetProjectionMatrix( rect canvas ) const = 0;
	virtual Matrix44 GetViewMatrix() const                    = 0;

protected:
	virtual ~RenderCamera() = default;

	void Register();
	void Unregister();
};

class RenderLight
{
public:
	virtual LightParameters GetLightParameters() const = 0;

protected:
	virtual ~RenderLight() = default;

	void Register();
	void Unregister();
};
