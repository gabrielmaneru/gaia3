#include "labColliders.h"

#include <core/app.h>
#include <editor/editorShell.h>
#include <editor/physicsDraw.h>
#include <math/mathHelpers.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/colliderAsset.h>
#include <physics/shapes/collisionHull.h>

#include <imgui.h>

#include <cfloat>
#include <string>

unique<Collider> MakeLabCollider( ColliderType type, const Vec3& scale )
{
	const Vec3  positive = Max( scale, -scale );
	const float across   = Max( positive.x, positive.z );
	if( type == ColliderType::Sphere )
		return new_unique<SphereCollider>( 0.6f * Max( across, positive.y ) );
	if( type == ColliderType::Capsule )
		return new_unique<CapsuleCollider>( 0.35f * across, 0.6f * positive.y );

	return new_unique<BoxCollider>( Vec3( 0.7f, 0.5f, 0.6f ) * positive );
}

unique<HullCollider> MakeLabHull( LabModel model, const Vec3& scale )
{
	static std::vector<ColliderPiece> files[static_cast<u32>( LabModel::Count )];
	constexpr const char*             kFiles[] = { "", "teapot", "suzanne", "bunny", "dragon" };

	std::vector<ColliderPiece>& pieces = files[static_cast<u32>( model )];
	if( pieces.empty() )
	{
		ColliderAsset::ReadFile( std::string( LABS_ASSETS_PATH "colliders/" ) + kFiles[static_cast<u32>( model )] + ".collider", pieces );
	}
	if( pieces.empty() )
		return new_unique<HullCollider>();

	constexpr float kSize = 1.4f;
	const Vec3      size  = pieces[0].hull.GetBounds().GetSize();
	return new_unique<HullCollider>( new_shared<CollisionHull>( pieces[0].hull, scale * Scalar( kSize / Max( size.x, Max( size.y, size.z ) ) ) ) );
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
