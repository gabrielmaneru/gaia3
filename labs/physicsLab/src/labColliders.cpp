#include "labColliders.h"

#include "labShapes.h"

#include <editor/debugDraw.h>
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
	switch( shape.type )
	{
	case ColliderType::Sphere:
		debugDraw::DrawSphere( shape.GetSphere( pose ), pose.rotation, color );
		break;
	case ColliderType::Box:
		debugDraw::DrawOrientedBox( shape.GetBox( pose ), color );
		break;
	case ColliderType::Capsule:
		debugDraw::DrawCapsule( shape.GetCapsule( pose ), pose.rotation, color );
		break;
	case ColliderType::Mesh:
		break;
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
		break;
	}
	return false;
}

void DrawLabContacts( const ContactManifold& manifold )
{
	constexpr float kArrowLength = 0.5f;
	for( u32 i = 0; i < manifold.pointCount; ++i )
	{
		const ContactPoint& point     = manifold.points[i];
		const Vec3          halfDepth = manifold.normal * Scalar( point.depth * 0.5f );
		debugDraw::DrawRay( Ray( point.position + halfDepth, manifold.normal ), kArrowLength, Color::V_Yellow, false );
		debugDraw::DrawLine( point.position - halfDepth, point.position + halfDepth, Color::V_Red, false );
		DrawLabPoint( point.position, Color::V_Yellow );
	}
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
