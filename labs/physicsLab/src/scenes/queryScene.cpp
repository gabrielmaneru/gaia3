#include "queryScene.h"

#include "labColliders.h"
#include "labEntities.h"

#include <components/physicsComponent.h>
#include <core/containers.h>
#include <editor/debugDraw.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <scene/entity.h>

#include <imgui.h>

#include <chrono>
#include <random>
#include <utility>

namespace
{
// Note: How many of the colliders the others don't have
int CountMissing( const std::vector<const Collider*>& colliders, const std::vector<const Collider*>& others )
{
	int count = 0;
	for( const Collider* collider : colliders )
	{
		if( !Contains( others, collider ) )
		{
			++count;
		}
	}
	return count;
}
} // namespace

QueryScene::QueryScene()
{
	m_Start                                 = AddHandle( "Start", Vec3( -5.0f, 1.5f, 1.5f ) );
	m_End                                   = AddHandle( "End", Vec3( 5.0f, -0.5f, 0.0f ) );
	GetHandle( m_Start ).transform.rotation = GetQuatFromEuler( Vec3( 20.0f, 30.0f, 0.0f ) );
}

const char* QueryScene::GetDescription() const
{
	return "What a world answers about the colliders in it, in orange. Move Start, and End for a ray.";
}

void QueryScene::Build()
{
	constexpr float kMeshSize = 2.66f;

	Clear();
	GetWorld().SetGravity( Vec3::V_Zero );
	Keep( AddLabMesh( "suzanne", kMeshSize, RigidTransform() ) );
	AddShapes();
}

void QueryScene::Clear()
{
	if( m_Zone != nullptr )
	{
		GetWorld().DestroyActor( m_Zone );
		m_Zone = nullptr;
	}
	m_Touched.clear();
	m_bHit = false;
	EntityScene::Clear();
}

void QueryScene::AddShapes()
{
	constexpr int          kCount   = 30;
	constexpr float        kSize    = 0.8f;
	constexpr ColliderType kTypes[] = { ColliderType::Sphere, ColliderType::Box, ColliderType::Capsule };

	std::mt19937                          random( 1 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	for( int i = 0; i < kCount; ++i )
	{
		const Quat around = GetQuatFromEuler( Vec3( 0.0f, unit( random ) * 180.0f, 0.0f ) );
		const Vec3 place( 3.5f + unit( random ) * 1.5f, unit( random ) * 2.0f, 0.0f );
		const Vec3 degrees = Vec3( unit( random ), unit( random ), unit( random ) ) * Scalar( 180.0f );

		Entity& entity = Keep( AddLabShape( kTypes[i % 3], kSize, RigidTransform( around.Rotate( place ), GetQuatFromEuler( degrees ) ) ) );
		entity.GetComponent<PhysicsComponent>()->SetBodyType( BodyType::Kinematic );
	}
}

RigidTransform QueryScene::GetStart() const
{
	return RigidTransform( GetHandles()[m_Start].transform );
}

unique<Collider> QueryScene::MakeCollider() const
{
	unique<Collider> collider = MakeLabCollider( m_Type, GetHandles()[m_Start].transform.scale );
	collider->SetPose( GetStart() );
	return collider;
}

bool QueryScene::IsTouched( const Entity& entity ) const
{
	return Contains( m_Touched, &entity.GetActor()->GetCollider() );
}

void QueryScene::UpdateZone()
{
	const Vec3 scale = GetHandles()[m_Start].transform.scale;
	if( m_Zone != nullptr && ( m_Query != Query::Detect || m_Zone->GetCollider().GetType() != m_Type || !( scale == m_ZoneScale ) ) )
	{
		GetWorld().DestroyActor( m_Zone );
		m_Zone = nullptr;
	}

	if( m_Query != Query::Detect )
		return;

	if( m_Zone == nullptr )
	{
		m_ZoneScale    = scale;
		m_StartedCount = 0;
		m_EndedCount   = 0;
		m_Touched.clear();

		CollisionFlags flags;
		flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
		unique<Collider> collider = MakeCollider();
		collider->SetCollisionFlags( flags );

		m_Zone = GetWorld().CreateActor();
		m_Zone->SetBodyType( BodyType::Static );
		m_Zone->SetCollider( std::move( collider ) );
	}
	m_Zone->SetInterpolatedPose( GetStart() );
}

void QueryScene::RunQuery()
{
	const RigidTransform start     = GetStart();
	const Vec3           move      = GetHandlePosition( m_End ) - start.position;
	const Vec3           direction = NormalizeSafe( move, Vec3::V_Right );

	m_bHit                                    = false;
	const std::vector<const Collider*> before = std::move( m_Touched );
	m_Touched.clear();
	const auto startTime = std::chrono::steady_clock::now();
	switch( m_Query )
	{
	case Query::Raycast:
		m_bHit = GetWorld().Raycast( Ray( start.position, direction ), move.Length(), m_Hit );
		break;
	case Query::Overlap:
		for( const Collider* collider : GetWorld().Overlap( *MakeCollider() ) )
		{
			m_Touched.push_back( collider );
		}
		break;
	case Query::Detect:
		for( const ColliderPair& pair : GetWorld().GetDetectedPairs() )
		{
			m_Touched.push_back( pair.first == &m_Zone->GetCollider() ? pair.second : pair.first );
		}
		break;
	case Query::Count:
		break;
	}
	m_QueryTime = std::chrono::duration<float, std::milli>( std::chrono::steady_clock::now() - startTime ).count();

	if( m_Query == Query::Detect )
	{
		m_StartedCount += CountMissing( m_Touched, before );
		m_EndedCount += CountMissing( before, m_Touched );
	}
	if( m_bHit )
	{
		m_Touched.push_back( m_Hit.collider );
	}
}

void QueryScene::Update()
{
	UpdateZone();

	// Note: Around the mesh, always facing it the same way
	const Vec3 turn( 0.0f, ToRadians( 20.0f ), 0.0f );
	for( Entity* entity : m_Entities )
	{
		PhysicsActor& actor = *entity->GetActor();
		if( actor.GetBody().GetType() != BodyType::Static )
		{
			actor.SetVelocity( Cross( turn, actor.GetCentroid() ), turn );
		}
	}
	RunQuery();

	for( Entity* entity : m_Entities )
	{
		DrawLabEntity( *entity, IsWireframe(), IsTouched( *entity ) );
	}

	const RigidTransform start = GetStart();
	if( m_Query != Query::Raycast )
	{
		DrawLabCollider( *MakeCollider(), Color::V_White );
		return;
	}

	const Vec3 end       = GetHandlePosition( m_End );
	const Vec3 direction = NormalizeSafe( end - start.position, Vec3::V_Right );
	const Vec3 stop      = m_bHit ? start.position + direction * Scalar( m_Hit.distance ) : end;
	debugDraw::DrawLine( start.position, stop, Color::V_White, false );

	if( m_bHit )
	{
		debugDraw::DrawLine( stop, end, Color::V_Gray, false );
		debugDraw::DrawRay( Ray( m_Hit.point, m_Hit.normal ), 0.7f, Color::V_Yellow, false );
		DrawLabPoint( m_Hit.point, Color::V_Yellow );
	}
}

bool QueryScene::RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const
{
	return handle == m_Start && m_Query != Query::Raycast && RaycastLabCollider( *MakeCollider(), ray, outHit );
}

void QueryScene::DrawWindow()
{
	static const char* const kQueryNames[]    = { "Raycast", "Overlap", "Detect" };
	static const char* const kQueryComments[] = {
	    "The first one the line meets, and where.",
	    "Every one the shape touches right now.",
	    "A collider of the world that detects the others instead of pushing them. An entity's is told once when one starts "
	    "touching it and once when it stops.",
	};

	int query = static_cast<int>( m_Query );
	ImGui::Combo( "Query", &query, kQueryNames, static_cast<int>( Query::Count ) );
	m_Query = static_cast<Query>( query );
	ImGui::TextWrapped( "%s", kQueryComments[query] );
	if( m_Query != Query::Raycast )
	{
		EditLabColliderType( "Shape", m_Type );
	}
	DrawPauseSettings();

	ImGui::Separator();
	if( m_Query == Query::Detect )
	{
		ImGui::Text( "%llu touching, %d started, %d ended", m_Touched.size(), m_StartedCount, m_EndedCount );
		return;
	}

	if( m_Query == Query::Overlap )
	{
		ImGui::Text( "%llu touched", m_Touched.size() );
	}
	else if( m_bHit )
	{
		ImGui::Text( "Hit at %.3f", m_Hit.distance );
		ImGui::Text( "Normal %.3f %.3f %.3f", m_Hit.normal.x, m_Hit.normal.y, m_Hit.normal.z );
	}
	else
	{
		ImGui::TextUnformatted( "No hit" );
	}
	ImGui::Text( "Took %.4f ms", m_QueryTime );
}
