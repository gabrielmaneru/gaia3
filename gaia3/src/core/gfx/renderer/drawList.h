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

// Note: Drawn in this order. Todo: A Translucent bucket, sorted back to front and blended without writing depth
enum class DrawBucket : u8
{
	Opaque,
	Cutout,
	Count
};

// One part of a renderable to draw, like a sub-mesh of a model
struct Drawable
{
	const Renderable*    renderable = nullptr;
	u32                  element    = 0;
	const MaterialEntry* material   = nullptr;
	DrawBucket           bucket     = DrawBucket::Opaque;

	// Note: In world space. The depth is measured at its center
	BoundingBox bounds;

	// Note: The renderable's model matrix, the same for all its drawables
	Matrix44 model;

	// Note: One bit for each DrawPass that draws it, see GetPassBit
	u32 passMask = 0;
};

// What a pass drew. A switch is when the shader or the material changes from one drawable to the next
struct DrawPassStats
{
	u32 draws            = 0;
	u32 shaderSwitches   = 0;
	u32 materialSwitches = 0;
};

class DrawList;

// Renderables add their drawables through it, for the passes they were gathered for
class DrawableWriter
{
public:
	// Note: Nothing is added for a null material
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

// What one frame draws, made during Renderer::Render. Each renderable adds its drawables once, even when several passes see it. Sort orders
// them in each pass and bucket by shader, then material, then depth from front to back. The shadow pass uses a single shader, so there the
// material goes first
class DrawList
{
public:
	static u32 GetPassBit( DrawPass pass ) { return 1u << static_cast<u32>( pass ); }

	// Note: The depth is measured from origin along forward. Main uses the camera's and Shadow the light's
	void SetView( DrawPass pass, const Vec3& origin, const Vec3& forward );

	// Note: Gets the drawables of the renderable, for the passes in passMask
	void Gather( const Renderable& renderable, u32 passMask );

	// Note: Fills every queue and the stats. If more is gathered, it has to be called again
	void Sort();

	const std::vector<Drawable>& GetDrawables() const { return m_Drawables; }

	// Note: Indices into GetDrawables, in the order they are drawn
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
