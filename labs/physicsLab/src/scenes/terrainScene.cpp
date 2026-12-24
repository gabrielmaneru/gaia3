#include "terrainScene.h"

#include "labColliders.h"
#include "labEntities.h"

#include <app/scene/entity.h>
#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/meshCollider.h>
#include <core/physics/collider/triangleCollider.h>
#include <core/physics/contacts/contacts.h>
#include <core/physics/physicsActor.h>
#include <core/physics/physicsWorld.h>
#include <core/physics/shapes/collisionMesh.h>

#include <imgui.h>

#include <iterator>

TerrainScene::TerrainScene()
{
	LabSetup& setup     = AddSetup( GetName(), "Bodies that roll down the hills. The triangles they touch are orange." );
	setup.view.distance = 17.0f;
	setup.view.pitch    = -38.0f;
	SetHelp( "It is a mesh of 8,192 triangles that never moves, and only its front stops. The triangles that push the same way share "
	         "their points, and the edges inside a flat part give no contacts of their own, so nothing catches on them. Details has "
	         "a shape to move over it." );

	m_Shape                                 = AddHandle( "Shape", Vec3( 0.0f, 1.6f, 0.0f ) );
	GetHandle( m_Shape ).transform.rotation = GetQuatFromEuler( Vec3( 0.0f, 25.0f, 0.0f ) );
	GetHandle( m_Shape ).bOnlyInDetails     = true;
}

void TerrainScene::Build()
{
	constexpr float        kSize    = 16.0f;
	constexpr float        kBody    = 0.55f;
	constexpr ColliderType kTypes[] = { ColliderType::Sphere, ColliderType::Box, ColliderType::Sphere, ColliderType::Capsule, ColliderType::Sphere, ColliderType::Cylinder };

	Clear();
	m_Next       = 0;
	m_StartCount = 0;
	Keep( AddLabMesh( "terrain", kSize, RigidTransform() ) );
	for( int i = 0; i < m_Count; ++i )
	{
		// Note: One group over each hill after the other, so they don't start inside each other
		RigidTransform start = MakeStart();
		start.position.y += static_cast<float>( i / 4 );
		Keep( AddLabShape( kTypes[i % std::size( kTypes )], kBody, start ) );
	}
}

RigidTransform TerrainScene::MakeStart()
{
	// Note: A bit to the side of the top of each hill, so nothing stays there
	const Vec3 kTops[] = { Vec3( -3.2f, 3.2f, -2.6f ), Vec3( 3.4f, 3.6f, -3.4f ), Vec3( 3.0f, 3.1f, 2.8f ), Vec3( -3.6f, 2.9f, 3.6f ) };

	const float count = static_cast<float>( m_StartCount );
	const Quat  turn  = GetQuatFromEuler( Vec3( count * 61.0f, count * 137.0f, count * 37.0f ) );
	const Vec3  aside = GetQuatFromEuler( Vec3( 0.0f, count * 137.0f, 0.0f ) ).Rotate( Vec3( 0.3f, 0.0f, 0.0f ) );
	const Vec3  top   = kTops[m_StartCount % static_cast<int>( std::size( kTops ) )];
	++m_StartCount;
	return RigidTransform( top + aside, turn );
}

unique<Collider> TerrainScene::MakeCollider() const
{
	return MakeLabCollider( m_Type, GetHandles()[m_Shape].transform.scale );
}

void TerrainScene::UpdateShape()
{
	const unique<Collider> collider = MakeCollider();
	const RigidTransform   pose     = GetShapePose();
	const PhysicsActor&    terrain  = *m_Entities[0]->GetActor();
	m_Manifolds.clear();
	AddContacts( *collider, pose, terrain.GetCollider(), terrain.GetBodyPose( 0 ), m_Manifolds );

	DrawLabCollider( *collider, pose, Color::V_White );
	for( ContactManifold& manifold : m_Manifolds )
	{
		manifold = manifold.Transformed( pose );
		manifold.Editor_DebugDraw();
		for( u32 i = 0; i < manifold.pointCount; ++i )
		{
			DrawTouched( manifold.points[i].feature.second );
		}
	}
}

void TerrainScene::DrawTouched( u32 feature ) const
{
	// Note: Over the terrain, or both would be drawn at the same depth
	constexpr float kAbove = 0.01f;

	const PhysicsActor& terrain  = *m_Entities[0]->GetActor();
	const MeshCollider& mesh     = static_cast<const MeshCollider&>( terrain.GetCollider() );
	const Triangle      triangle = mesh.GetMesh()->GetTriangle( TriangleCollider::GetSurfaceTriangle( feature ) );
	const Vec3          above    = Normalize( Cross( triangle.b - triangle.a, triangle.c - triangle.a ) ) * Scalar( kAbove );
	debugDraw::DrawTriangle( triangle.a + above, triangle.b + above, triangle.c + above, Color::V_Orange );
}

void TerrainScene::Update()
{
	// Note: One of the bodies goes back up each time, so they never stop coming down
	constexpr float kInterval = 0.3f;
	if( HasPassed( kInterval ) )
	{
		PhysicsActor& actor = *m_Entities[m_Next + 1]->GetActor();
		actor.SetInterpolatedPose( MakeStart() );
		actor.SetVelocity( Vec3::V_Zero, Vec3::V_Zero );
		m_Next = ( m_Next + 1 ) % static_cast<int>( m_Entities.size() - 1 );
	}

	for( Entity* entity : m_Entities )
	{
		DrawLabEntity( *entity, GetLook() );
	}

	const RigidBody& terrain = m_Entities[0]->GetActor()->GetBody();
	for( const Contact& contact : GetWorld().GetContacts() )
	{
		if( ( contact.first != &terrain && contact.second != &terrain ) || !contact.manifold.IsTouching() )
			continue;

		for( u32 i = 0; i < contact.manifold.pointCount; ++i )
		{
			const ContactFeature& feature = contact.manifold.points[i].feature;
			DrawTouched( contact.first == &terrain ? feature.first : feature.second );
		}
	}

	if( ShowsDetails() )
	{
		UpdateShape();
	}
}

bool TerrainScene::RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const
{
	return RaycastLabCollider( *MakeCollider(), GetShapePose(), ray, outHit );
}

void TerrainScene::DrawWindow()
{
	ImGui::SliderInt( "Bodies", &m_Count, 1, 200 );
	if( ImGui::IsItemDeactivatedAfterEdit() )
	{
		Build();
	}
	DrawPauseSettings();
}

void TerrainScene::DrawDetails()
{
	EditLabColliderType( "Shape to move", m_Type );
	DrawLabContactsText( m_Manifolds );
	ImGui::Separator();
	ImGui::Text( "Step %.3f ms", GetWorld().Editor_GetStepCost() );
}
