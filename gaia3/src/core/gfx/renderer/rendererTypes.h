#pragma once

#include <core/math/boundingBox.h>
#include <core/math/matrix.h>
#include <core/math/vector.h>
#include <core/system/types.h>
#include <core/utils/color.h>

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

// Note: Must match the draw modes in shaders/default.glsl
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

// Note: depthBias is in the depth of the shadow map, from 0 to 1. normalBias is in texels, along the normal of the surface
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

	// Note: Has the intensity already in it
	Color color = Color::V_White;

	Vec3  position;
	Vec3  direction = Vec3::V_Front;
	float range     = 0.0f;

	// Note: The shadow map covers a box that starts at position, shadowSize wide and shadowDepth long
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

	// Note: When it is false, cut-out materials are drawn whole
	bool bAlphaTest = true;

	// Note: -1 without a shadow, and then shadowMap is a placeholder that is never sampled
	int      shadowLight = -1;
	Matrix44 shadowMatrix;
	u32      shadowMap          = 0;
	float    shadowDepthBias    = 0.0f;
	float    shadowNormalOffset = 0.0f;

	// Note: The shader of the shadow pass, only set during it
	const Shader* shadowShader = nullptr;
};

// The result of a click. triangle is the index of the triangle in the ModelDrawData of the renderable
struct PickResult
{
	const Renderable* renderable = nullptr;
	u32               triangle   = 0;
};

class Renderable
{
public:
	// Called once a frame, before any pass draws. Prepares what its draws share, like the pose of a skinned model
	virtual void PrepareDraw() {}

	// Adds what it draws this frame, with one drawable for each part, like the sub-meshes of a model. Called after PrepareDraw
	virtual void GatherDrawables( DrawableWriter& writer ) const {}

	virtual Matrix44 GetModelMatrix() const = 0;

	// Draws one of its drawables. The renderer already bound the shader and the material, which is context.shadowShader in the shadow pass. So
	// only the drawable's own values are left, like context.model
	virtual void Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass ) const = 0;

	// A world box around everything it draws this frame. Called after PrepareDraw. Renderables with an empty box are never culled
	virtual BoundingBox GetWorldBoundingBox() const { return BoundingBox(); }

	// Draws its triangles into the pick pass, see Model::Editor_DrawPick. By default it can't be clicked
	virtual void Editor_DrawPick( const DrawContext& context, const Shader& pickShader ) const {}

	// The nearest of its triangles that the ray hits within maxDistance, in the world. outTriangle counts like in PickResult. By default it
	// can't be hit
	virtual bool RaycastWorld( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle ) const { return false; }

	static constexpr u32 kNoHandle = ~0u;

	// Note: Its handle while it is registered in the renderer, kNoHandle otherwise
	u32 GetRenderHandle() const { return m_RenderHandle; }

protected:
	virtual ~Renderable() = default;

private:
	u32 m_RenderHandle = kNoHandle;

	// Note: Its leaf in the renderer's tree, kNoHandle when it is out of it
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
};

class RenderLight
{
public:
	virtual LightParameters GetLightParameters() const = 0;

protected:
	virtual ~RenderLight() = default;
};
