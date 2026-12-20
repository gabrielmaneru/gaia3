#pragma once

#include <physics/collider/collider.h>

#include <vector>

// Several convex solids as one, its shapes, so together they can be hollow and still move. They only change through it
class CompoundCollider : public Collider
{
public:
	// Note: Asserts it is convex and alone. Its pose is from this one, and its density multiplies its volume in the mass, with 0
	// for one that is only there to be touched. Like moving a shape, it changes the body's mass properties
	const Collider&  AddShape( unique<Collider> shape, const RigidTransform& pose = RigidTransform::V_Identity, float density = 1.0f );
	unique<Collider> RemoveShape( u32 index );

	u32             GetShapeCount() const override { return static_cast<u32>( m_Shapes.size() ); }
	const Collider& GetShape( u32 index ) const override { return *m_Shapes[index].collider; }

	// Note: From the last UpdateShapePosesFromCollider
	BoundingBox GetShapeBounds( u32 index ) const override { return m_Shapes[index].bounds; }

	const RigidTransform& GetShapePose( u32 index ) const override { return m_Shapes[index].pose; }
	void                  SetShapePose( u32 index, const RigidTransform& pose );

	// Note: What each one touches. This one's are all of them together, only to skip what none of them touches
	void SetShapeFlags( u32 index, const CollisionFlags& flags ) override;

	// Note: To every shape
	void SetCollisionFlags( const CollisionFlags& flags ) override;

	ColliderType GetType() const override { return ColliderType::Compound; }

	// Note: The feature also has the shape's number
	u32        MakeShapeFeature( u32 shape, u32 feature ) const override;
	static u32 GetFeatureShape( u32 shapeFeature );

	// Note: The hull's around all its shapes, on their surface and without a feature, as together they aren't convex
	void GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;

	// Note: Without any shape that touches something
	bool        IsEmpty() const override;
	BoundingBox GetBounds() const override;
	Vec3        GetCentroid() const override;
	bool        Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;
	void        UpdateShapePosesFromCollider() override;

	// Note: Where its shapes overlap counts twice. Without any that weighs, a sphere's one unit across
	MassProperties GetMassProperties() const override;

private:
	struct Shape
	{
		unique<Collider> collider;
		RigidTransform   pose;
		float            density = 1.0f;
		BoundingBox      bounds;
	};

	void UpdateFlags();

	std::vector<Shape> m_Shapes;
};
