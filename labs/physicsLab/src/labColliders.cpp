#include "labColliders.h"

#include <core/app.h>
#include <editor/editorShell.h>
#include <editor/physicsDraw.h>
#include <math/mathHelpers.h>
#include <math/shapes/capsule.h>
#include <math/shapes/orientedBox.h>
#include <math/shapes/ray.h>
#include <math/shapes/sphere.h>

#include <imgui.h>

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

void DrawLabCollider( const ColliderShape& shape, const RigidTransform& pose, const Color& color )
{
	if( shape.type != ColliderType::Mesh )
	{
		DrawColliderShape( App::GetEditor()->GetDebugDraw(), shape, pose, color );
	}
}

bool RaycastLabCollider( const ColliderShape& shape, const RigidTransform& pose, const Ray& ray, RayHit& outHit )
{
	switch( shape.type )
	{
	case ColliderType::Sphere:
		return Raycast( ray, shape.GetSphere( pose ), outHit );
	case ColliderType::Box:
		return Raycast( ray, shape.GetBox( pose ), outHit );
	case ColliderType::Capsule:
		return Raycast( ray, shape.GetCapsule( pose ), outHit );
	case ColliderType::Mesh:
	case ColliderType::Hull:
		break;
	}
	return false;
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
