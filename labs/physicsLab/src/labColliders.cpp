#include "labColliders.h"

#include <core/app.h>
#include <editor/editorShell.h>
#include <editor/physicsDraw.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/compoundCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/colliderAsset.h>
#include <physics/shapes/collisionHull.h>

#include <imgui.h>

#include <algorithm>
#include <cfloat>
#include <iterator>
#include <string>

namespace
{
// Note: About as big as the other colliders
constexpr float kModelSize = 1.4f;

const std::vector<ColliderPiece>& GetLabPieces( LabModel model, bool bInPieces )
{
	constexpr const char*             kFiles[] = { "", "teapot", "suzanne", "bunny", "dragon" };
	static std::vector<ColliderPiece> files[std::size( kFiles )][2];

	std::vector<ColliderPiece>& pieces = files[static_cast<u32>( model )][bInPieces ? 1 : 0];
	if( pieces.empty() )
	{
		ColliderAsset::ReadFile( std::string( LABS_ASSETS_PATH "colliders/" ) + kFiles[static_cast<u32>( model )] + ( bInPieces ? "_comp.collider" : "_hull.collider" ), pieces );
	}
	return pieces;
}
} // namespace

unique<Collider> MakeLabCollider( ColliderType type, const Vec3& scale )
{
	const Vec3  positive = Max( scale, -scale );
	const float across   = Max( positive.x, positive.z );
	if( type == ColliderType::Sphere )
		return new_unique<SphereCollider>( 0.6f * Max( across, positive.y ) );
	if( type == ColliderType::Capsule )
		return new_unique<CapsuleCollider>( 0.35f * across, 0.6f * positive.y );
	if( type == ColliderType::Cylinder )
		return new_unique<CylinderCollider>( 0.45f * across, 0.6f * positive.y );

	return new_unique<BoxCollider>( Vec3( 0.7f, 0.5f, 0.6f ) * positive );
}

unique<HullCollider> MakeLabHull( LabModel model, const Vec3& scale )
{
	const std::vector<ColliderPiece>& pieces = GetLabPieces( model, false );
	if( pieces.empty() )
		return new_unique<HullCollider>();

	// Note: Models are often standing on their origin, and a gizmo is easier to use in the middle
	const ConvexHull& hull     = pieces[0].hull;
	const ConvexHull  centered = hull.Transformed( MakeTranslation( -CollisionHull( hull ).GetMass().centroid ) );

	const Vec3 size = hull.GetBounds().GetSize();
	return new_unique<HullCollider>( new_shared<CollisionHull>( centered, scale * Scalar( kModelSize / Max( size.x, Max( size.y, size.z ) ) ) ) );
}

unique<Collider> MakeLabCompound( LabModel model, const Vec3& scale, bool bInPieces )
{
	unique<CompoundCollider>          compound = new_unique<CompoundCollider>();
	const std::vector<ColliderPiece>& pieces   = GetLabPieces( model, bInPieces && model != LabModel::Dragon );
	if( pieces.size() < 2 )
	{
		compound->AddPiece( MakeLabHull( model, scale ) );
		return compound;
	}

	BoundingBox bounds;
	for( const ColliderPiece& piece : pieces )
	{
		bounds.Add( piece.hull.GetBounds() );
	}
	const Vec3 size = bounds.GetSize();
	for( const ColliderPiece& piece : pieces )
	{
		const ConvexHull centered = piece.hull.Transformed( MakeTranslation( -bounds.GetCenter() ) );
		compound->AddPiece( new_unique<HullCollider>( new_shared<CollisionHull>( centered, scale * Scalar( kModelSize / Max( size.x, Max( size.y, size.z ) ) ) ) ) );
	}
	return compound;
}

void DrawLabCollider( const Collider& collider, const Color& color )
{
	if( collider.GetType() != ColliderType::Mesh )
	{
		DrawCollider( App::GetEditor()->GetDebugDraw(), collider, collider.GetPose(), color );
	}
}

bool RaycastLabCollider( const Collider& collider, const Ray& ray, RayHit& outHit )
{
	return collider.GetType() != ColliderType::Mesh && collider.Raycast( ray, FLT_MAX, outHit );
}

void DrawLabContacts( const ContactManifold& manifold )
{
	DrawContacts( App::GetEditor()->GetDebugDraw(), manifold );
}

void DrawLabContactsText( const std::vector<ContactManifold>& manifolds )
{
	if( manifolds.empty() )
	{
		ImGui::TextUnformatted( "Apart" );
	}

	for( const ContactManifold& manifold : manifolds )
	{
		ImGui::Text( "Normal %.3f %.3f %.3f", manifold.normal.x, manifold.normal.y, manifold.normal.z );
		for( u32 i = 0; i < manifold.pointCount; ++i )
		{
			// Note: The ones without a number are -1
			const ContactFeature& feature = manifold.points[i].feature;
			ImGui::BulletText( "%.3f deep, features %d and %d", manifold.points[i].depth, static_cast<int>( feature.first ), static_cast<int>( feature.second ) );
		}
	}
}

bool EditLabColliderType( const char* label, ColliderType& type )
{
	constexpr ColliderType kTypes[] = { ColliderType::Sphere, ColliderType::Box, ColliderType::Capsule, ColliderType::Cylinder };

	int        index    = static_cast<int>( std::find( std::begin( kTypes ), std::end( kTypes ), type ) - std::begin( kTypes ) );
	const bool bChanged = ImGui::Combo( label, &index, "Sphere\0Box\0Capsule\0Cylinder\0" );
	type                = kTypes[index];
	return bChanged;
}
