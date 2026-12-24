#pragma once

#include <core/physics/collider/collider.h>

#include <vector>

// Several convex shapes that act as one collider, so it can be hollow and still move
class CompoundCollider : public Collider
{
public:
	// Note: The shape has to be convex, and not a compound. The pose is in the compound's space. The density multiplies the shape's volume
	// in the mass, and 0 is for a shape that only has to be touched. The body's mass properties change with it
	const Collider&  AddShape( unique<Collider> shape, const RigidTransform& pose = RigidTransform::V_Identity, float density = 1.0f );
	unique<Collider> RemoveShape( u32 index );

	u32             GetShapeCount() const override { return static_cast<u32>( m_Shapes.size() ); }
	const Collider& GetShape( u32 index ) const override { return *m_Shapes[index].collider; }

	const RigidTransform& GetShapePose( u32 index ) const override { return m_Shapes[index].pose; }
	void                  SetShapePose( u32 index, const RigidTransform& pose );

	// Note: The compound's own flags are those of all its shapes together, to skip what none of them touches
	void SetShapeFlags( u32 index, const CollisionFlags& flags ) override;

	// Note: Sets the flags of every shape
	void SetCollisionFlags( const CollisionFlags& flags ) override;

	ColliderType GetType() const override { return ColliderType::Compound; }

	// Note: Of the hull around all the shapes. The point is on the surface and has no feature, as a compound isn't convex
	void GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;

	// Note: Whether no shape touches anything
	bool        IsEmpty() const override;
	BoundingBox GetBounds() const override;
	Vec3        GetCentroid() const override;
	bool        Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;

	// Note: Where shapes overlap, the mass counts twice. If nothing has mass, it gives those of a sphere of 1 unit across
	MassProperties GetMassProperties() const override;

	// Note: Of only these shapes, by index
	MassProperties GetMassProperties( const std::vector<u32>& shapes ) const;

	void Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid = false ) const override;

private:
	struct Shape
	{
		unique<Collider> collider;
		RigidTransform   pose;
		float            density = 1.0f;
	};

	void UpdateFlags();

	std::vector<Shape> m_Shapes;
};
