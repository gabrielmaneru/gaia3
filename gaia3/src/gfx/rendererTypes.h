#pragma once

#include <core/types.h>
#include <gfx/color.h>
#include <math/matrix.h>
#include <math/vector.h>

#include <vector>

class Shader;
class Renderable;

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
	Vec3  direction = Vec3( 0.0f, 0.0f, -1.0f );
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

	virtual Matrix44 GetModelMatrix() const                   = 0;
	virtual void     Draw( const DrawContext& context ) const = 0;

	// Draws only depth into the shadow map, seen through context.shadowMatrix. Renderables that cast no shadow
	// keep the default
	virtual void DrawShadow( const DrawContext& context, const Shader& shadowShader ) const {}

	// Draws its triangles into the pick pass, see Model::DrawPick. Renderables that can't be clicked keep the
	// default
	virtual void DrawPick( const DrawContext& context, const Shader& pickShader ) const {}

protected:
	virtual ~Renderable() = default;

	void Register();
	void Unregister();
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
