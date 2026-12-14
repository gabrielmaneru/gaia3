#include "labColliders.h"

#include <core/app.h>
#include <editor/editorShell.h>
#include <editor/physicsDraw.h>
#include <math/mathHelpers.h>
#include <math/shapes/ray.h>
#include <physics/colliderAsset.h>
#include <physics/shapeQueries.h>
#include <physics/shapes/collisionHull.h>

#include <imgui.h>

#include <cfloat>
#include <string>

ColliderShape MakeLabCollider( ColliderType type, const Vec3& scale )
{
	const Vec3  positive = Max( scale, -scale );
	const float across   = Max( positive.x, positive.z );

	ColliderShape shape;
	shape.type       = type;
	shape.halfSize   = Vec3( 0.7f, 0.5f, 0.6f ) * positive;
	shape.radius     = type == ColliderType::Sphere ? 0.6f * Max( across, positive.y ) : 0.35f * across;
	shape.halfHeight = 0.6f * positive.y;
	return shape;
}

ColliderShape MakeLabHull( LabModel model, const Vec3& scale )
{
	static std::vector<ConvexHull> hulls[static_cast<u32>( LabModel::Count )];
	constexpr const char*          kFiles[] = { "", "teapot", "suzanne", "bunny", "dragon" };

	std::vector<ConvexHull>& pieces = hulls[static_cast<u32>( model )];
	if( pieces.empty() )
	{
		std::vector<ColliderPiece> read;
		ColliderAsset::ReadFile( std::string( LABS_ASSETS_PATH "colliders/" ) + kFiles[static_cast<u32>( model )] + ".collider", read );
		for( const ColliderPiece& piece : read )
		{
			pieces.push_back( piece.hull );
		}
	}

	BoundingBox bounds;
	for( const ConvexHull& piece : pieces )
	{
		bounds.Add( piece.GetBounds() );
	}
	constexpr float kSize = 1.4f;
	const Vec3      size  = bounds.IsEmpty() ? Vec3::V_One : bounds.GetSize();

	ColliderShape shape;
	shape.type     = ColliderType::Hull;
	shape.hull     = new_shared<CollisionHull>( pieces, scale * Scalar( kSize / Max( size.x, Max( size.y, size.z ) ) ) );
	shape.rotation = shape.hull->GetMass().axes;
	return shape;
}

void DrawLabCollider( const ColliderShape& shape, const RigidTransform& pose, const Color& color )
{
	if( shape.type != ColliderType::Mesh )
	{
		DrawColliderShape( App::GetEditor()->GetDebugDraw(), shape, pose, color );
	}
}

bool RaycastLabCollider( const ColliderShape& shape, const RigidTransform& pose, const Ray& ray, RayHit& outHit )
{
	return shape.type != ColliderType::Mesh && RaycastShape( ray, FLT_MAX, shape, pose, outHit );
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
			ImGui::BulletText( "%.3f deep, feature %llx", manifold.points[i].depth, manifold.points[i].feature );
		}
	}
}

bool EditLabColliderType( const char* label, ColliderType& type )
{
	int        index    = static_cast<int>( type );
	const bool bChanged = ImGui::Combo( label, &index, "Sphere\0Box\0Capsule\0" );
	type                = static_cast<ColliderType>( index );
	return bChanged;
}
