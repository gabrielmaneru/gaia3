#pragma once

#include <core/math/boundingBox.h>
#include <core/math/matrix.h>
#include <core/math/vector.h>
#include <core/system/types.h>

#include <vector>

class Renderable;
struct MaterialEntry;

enum class DrawPass : u8
{
	Shadow,
	Main,
	Count
};

// Note: In drawing order within a pass. Todo: A Translucent bucket, sorted back to front and drawn blended without
// writing depth, once materials have an opacity or a test needs one
enum class DrawBucket : u8
{
	Opaque,
	Cutout,
	Count
};

// Note: One element of a renderable to draw, like a model's sub-mesh
struct Drawable
{
	const Renderable*    renderable = nullptr;
	u32                  element    = 0;
	const MaterialEntry* material   = nullptr;
	DrawBucket           bucket     = DrawBucket::Opaque;

	// Note: In world space, the element's own when it has one, its depth is taken at the center
	BoundingBox bounds;

	// Note: The renderable's model matrix, asked once for all its drawables
	Matrix44 model;

	// Note: A bit per DrawPass it is drawn in, see GetPassBit
	u32 passMask = 0;
};

// Note: How a pass's queues draw once sorted, counting a switch each time a drawable's shader or material differs
// from the one before
struct DrawPassStats
{
	u32 draws            = 0;
	u32 shaderSwitches   = 0;
	u32 materialSwitches = 0;
};

class DrawList;

// Note: What a renderable adds its drawables through, each into the passes it was gathered for
class DrawableWriter
{
public:
	// Note: A null material adds nothing, as it draws nothing
	void Add( u32 element, const MaterialEntry* material, const BoundingBox& bounds );

	const Matrix44& GetModelMatrix() const { return m_ModelMatrix; }

private:
	DrawableWriter( DrawList& list, const Renderable& renderable, u32 passMask );

	DrawList&         m_List;
	const Renderable& m_Renderable;
	const Matrix44    m_ModelMatrix;
	u32               m_PassMask = 0;

	friend class DrawList;
};

// What one frame draws, built during Renderer::Render like a DrawContext. Renderables add their drawables once, even
// when several passes see them, and only Sort orders them: in each pass and bucket by shader, then material, then
// depth from the pass's view front to back. The shadow pass draws with one shader, so it orders by material first
class DrawList
{
public:
	static u32 GetPassBit( DrawPass pass ) { return 1u << static_cast<u32>( pass ); }

	// Note: Depth is measured from origin along forward, the camera's for Main and the light's for Shadow
	void SetView( DrawPass pass, const Vec3& origin, const Vec3& forward );

	// Note: Asks the renderable for its drawables, for the passes in passMask
	void Gather( const Renderable& renderable, u32 passMask );

	// Note: Fills every queue in order and the stats. Gathering more afterwards needs another Sort
	void Sort();

	const std::vector<Drawable>& GetDrawables() const { return m_Drawables; }

	// Note: Indices into GetDrawables, in drawing order
	const std::vector<u32>& GetQueue( DrawPass pass, DrawBucket bucket ) const;

	const DrawPassStats& GetStats( DrawPass pass ) const { return m_Stats[static_cast<u32>( pass )]; }

private:
	struct View
	{
		Vec3 origin;
		Vec3 forward = Vec3::V_Front;
	};

	static constexpr u32 kPassCount   = static_cast<u32>( DrawPass::Count );
	static constexpr u32 kBucketCount = static_cast<u32>( DrawBucket::Count );

	std::vector<Drawable> m_Drawables;
	View                  m_Views[kPassCount];
	std::vector<u32>      m_Queues[kPassCount][kBucketCount];
	DrawPassStats         m_Stats[kPassCount];

	friend class DrawableWriter;
};
