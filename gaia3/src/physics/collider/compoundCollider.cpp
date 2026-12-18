#include "compoundCollider.h"

#include <core/log.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>

#include <cfloat>
#include <utility>

namespace
{
// Note: The last one is for all of the piece
constexpr u32 kFeatureBits  = 16;
constexpr u32 kWholeFeature = ( 1u << kFeatureBits ) - 1;
} // namespace

u32 CompoundCollider::MakePieceFeature( u32 piece, u32 feature )
{
	return piece << kFeatureBits | Min( feature, kWholeFeature );
}

u32 CompoundCollider::GetFeaturePiece( u32 pieceFeature )
{
	return pieceFeature >> kFeatureBits;
}

const Collider& CompoundCollider::AddPiece( unique<Collider> piece, const RigidTransform& pose, float density )
{
	GAIA_ASSERT( piece != nullptr && !piece->IsSurface() && piece->GetType() != ColliderType::Compound );
	GAIA_ASSERT( piece->m_Body == nullptr && piece->m_Handle == kNoHandle );
	GAIA_ASSERT( density >= 0.0f );
	m_Pieces.push_back( Piece{ std::move( piece ), pose, density, {} } );
	UpdateFlags();
	PlacePieces();
	return *m_Pieces.back().collider;
}

unique<Collider> CompoundCollider::RemovePiece( u32 index )
{
	GAIA_ASSERT( index < GetPieceCount() );
	unique<Collider> piece = std::move( m_Pieces[index].collider );
	m_Pieces.erase( m_Pieces.begin() + index );
	UpdateFlags();
	return piece;
}

void CompoundCollider::SetPiecePose( u32 index, const RigidTransform& pose )
{
	GAIA_ASSERT( index < GetPieceCount() );
	m_Pieces[index].pose = pose;
	PlacePieces();
}

void CompoundCollider::SetPieceFlags( u32 index, const CollisionFlags& flags )
{
	GAIA_ASSERT( index < GetPieceCount() );
	m_Pieces[index].collider->SetCollisionFlags( flags );
	UpdateFlags();
}

void CompoundCollider::SetCollisionFlags( const CollisionFlags& flags )
{
	for( const Piece& piece : m_Pieces )
	{
		piece.collider->SetCollisionFlags( flags );
	}
	Collider::SetCollisionFlags( flags );
}

void CompoundCollider::UpdateFlags()
{
	CollisionFlags all;
	all.types   = 0;
	all.resolve = 0;
	all.detect  = 0;
	for( const Piece& piece : m_Pieces )
	{
		const CollisionFlags& flags = piece.collider->GetCollisionFlags();
		all.types |= flags.types;
		all.resolve |= flags.resolve;
		all.detect |= flags.detect;
	}

	// Note: A type that one piece resolves and another detects gets the strongest
	all.detect &= ~all.resolve;
	Collider::SetCollisionFlags( all );
}

void CompoundCollider::PlacePieces()
{
	const RigidTransform pose = GetPose();
	for( Piece& piece : m_Pieces )
	{
		piece.collider->SetPose( pose * piece.pose );
		piece.bounds = piece.collider->GetBounds();
	}
}

void CompoundCollider::GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const
{
	outSupport           = { GetPose().position };
	const Vec3 outward   = NormalizeSafe( direction );
	float      bestReach = -FLT_MAX;
	for( const Piece& piece : m_Pieces )
	{
		if( piece.collider->IsEmpty() )
			continue;

		SupportPointInfo support;
		piece.collider->GetSupportPoint( direction, support );
		const Vec3  point = support.point + outward * Scalar( piece.collider->GetRadius() );
		const float reach = point.Dot( outward );
		if( reach > bestReach )
		{
			bestReach  = reach;
			outSupport = { point };
		}
	}
}

bool CompoundCollider::IsEmpty() const
{
	for( const Piece& piece : m_Pieces )
	{
		if( !piece.collider->IsEmpty() )
			return false;
	}
	return true;
}

BoundingBox CompoundCollider::GetBounds() const
{
	BoundingBox bounds;
	for( const Piece& piece : m_Pieces )
	{
		if( !piece.collider->IsEmpty() )
		{
			bounds.Add( piece.bounds );
		}
	}
	if( bounds.IsEmpty() )
	{
		bounds.Add( GetPose().position );
	}
	return bounds;
}

Vec3 CompoundCollider::GetCentroid() const
{
	return TransformPoint( GetPose(), GetMassProperties().centroid );
}

bool CompoundCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	bool  bHit     = false;
	float distance = maxDistance;
	for( const Piece& piece : m_Pieces )
	{
		RayHit hit;
		if( piece.collider->Raycast( ray, distance, hit ) )
		{
			bHit     = true;
			distance = hit.distance;
			outHit   = hit;
		}
	}
	return bHit;
}

MassProperties CompoundCollider::GetMassProperties() const
{
	std::vector<MassProperties> solids;
	for( const Piece& piece : m_Pieces )
	{
		if( piece.collider->IsEmpty() || piece.density == 0.0f )
			continue;

		MassProperties& solid = solids.emplace_back( piece.collider->GetMassProperties() );
		solid.volume *= piece.density;
		solid.centroid = TransformPoint( piece.pose, solid.centroid );
		solid.axes     = piece.pose.rotation * solid.axes;
	}
	if( !solids.empty() )
		return CombineMassProperties( solids );

	MassProperties result;
	result.inertia = Vec3::V_One * Scalar( 0.1f );
	return result;
}
