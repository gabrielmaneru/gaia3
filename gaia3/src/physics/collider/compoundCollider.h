#pragma once

#include <physics/collider/collider.h>

#include <vector>

// Several convex solids as one, its pieces, so together they can have any shape and still move. They only change through it
class CompoundCollider : public Collider
{
public:
	// Note: Asserts it is convex and alone. Its pose is from this one, and its density multiplies its volume in the mass, with 0
	// for one that is only there to be touched. Like moving a piece, it changes the body's mass properties
	const Collider&  AddPiece( unique<Collider> piece, const RigidTransform& pose = RigidTransform::V_Identity, float density = 1.0f );
	unique<Collider> RemovePiece( u32 index );

	u32             GetPieceCount() const override { return static_cast<u32>( m_Pieces.size() ); }
	const Collider& GetPiece( u32 index ) const override { return *m_Pieces[index].collider; }

	// Note: As they were last placed
	BoundingBox GetPieceBounds( u32 index ) const override { return m_Pieces[index].bounds; }

	const RigidTransform& GetPiecePose( u32 index ) const { return m_Pieces[index].pose; }
	void                  SetPiecePose( u32 index, const RigidTransform& pose );

	// Note: What each one touches. This one's are all of them together, only to skip what none of them touches
	void SetPieceFlags( u32 index, const CollisionFlags& flags );

	// Note: To every piece
	void SetCollisionFlags( const CollisionFlags& flags ) override;

	ColliderType GetType() const override { return ColliderType::Compound; }

	// Note: A feature of the whole compound, from the piece's number in it and one of the piece's own features
	static u32 MakePieceFeature( u32 piece, u32 feature );
	static u32 GetFeaturePiece( u32 pieceFeature );

	// Note: The hull's around all its pieces, on their surface and without a feature, as together they aren't convex
	void GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override;

	// Note: Without any piece that touches something
	bool        IsEmpty() const override;
	BoundingBox GetBounds() const override;
	Vec3        GetCentroid() const override;
	bool        Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override;
	void        PlacePieces() override;

	// Note: Where its pieces overlap counts twice. Without any that weighs, a sphere's one unit across
	MassProperties GetMassProperties() const override;

private:
	struct Piece
	{
		unique<Collider> collider;
		RigidTransform   pose;
		float            density = 1.0f;
		BoundingBox      bounds;
	};

	void UpdateFlags();

	std::vector<Piece> m_Pieces;
};
