#include "queryScene.h"

#include "labColliders.h"
#include "labModels.h"

#include <editor/debugDraw.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <physics/collisionMesh.h>

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <random>

QueryScene::QueryScene()
{
	m_Start                                 = AddHandle( "Start", Vec3( -5.0f, 1.5f, 1.5f ) );
	m_End                                   = AddHandle( "End", Vec3( 5.0f, -0.5f, 0.0f ) );
	GetHandle( m_Start ).transform.rotation = GetQuatFromEuler( Vec3( 20.0f, 30.0f, 0.0f ) );

	m_World.SetGravity( Vec3::V_Zero );
	m_Zone.GetCollisionFlags().SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	AddObjects();
}

QueryScene::~QueryScene()
{
	if( m_bZoneAdded )
	{
		m_World.RemoveCollider( &m_Zone );
	}
	for( const unique<Object>& object : m_Objects )
	{
		m_World.RemoveCollider( &object->collider );
		m_World.RemoveBody( &object->body );
	}
}

const char* QueryScene::GetDescription() const
{
	return "What a world answers about the colliders in it, in orange. Move Start, and End for the first two.";
}

void QueryScene::AddObjects()
{
	const ModelData& model = GetLabModel( LabModel::Suzanne );
	ColliderShape    mesh;
	mesh.type = ColliderType::Mesh;
	mesh.mesh = new_shared<CollisionMesh>( model.positions, model.indices );
	m_Objects.push_back( new_unique<Object>() );
	m_Objects[0]->collider.SetShape( mesh );
	m_World.AddCollider( &m_Objects[0]->collider );
	m_World.AddBody( &m_Objects[0]->body );

	constexpr int                         kCount = 30;
	std::mt19937                          random( 1 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	for( int i = 0; i < kCount; ++i )
	{
		const Quat around = GetQuatFromEuler( Vec3( 0.0f, unit( random ) * 180.0f, 0.0f ) );
		const Vec3 place( 3.5f + unit( random ) * 1.5f, unit( random ) * 2.0f, 0.0f );
		const Vec3 degrees = Vec3( unit( random ), unit( random ), unit( random ) ) * Scalar( 180.0f );

		Object& object = *m_Objects.emplace_back( new_unique<Object>() );
		object.body.SetType( BodyType::Kinematic );
		object.body.Place( RigidTransform( around.Rotate( place ), GetQuatFromEuler( degrees ) ) );
		object.collider.SetShape( MakeLabCollider( static_cast<ColliderType>( i % 3 ), Vec3::V_One * Scalar( 0.8f ) ) );
		object.collider.SetBody( &object.body );
		m_World.AddBody( &object.body );
		m_World.AddCollider( &object.collider );
	}
}

RigidTransform QueryScene::GetStart() const
{
	return RigidTransform( GetHandles()[m_Start].transform );
}

ColliderShape QueryScene::MakeShape() const
{
	return MakeLabCollider( m_Type, GetHandles()[m_Start].transform.scale );
}

bool QueryScene::IsTouched( const Collider& collider ) const
{
	return std::find( m_Touched.begin(), m_Touched.end(), &collider ) != m_Touched.end();
}

void QueryScene::UpdateZone()
{
	if( m_bZoneAdded != ( m_Query == Query::Detect ) )
	{
		m_bZoneAdded = !m_bZoneAdded;
		m_bZoneAdded ? m_World.AddCollider( &m_Zone ) : m_World.RemoveCollider( &m_Zone );
		m_Zone.startedCount = 0;
		m_Zone.endedCount   = 0;
	}

	if( m_bZoneAdded )
	{
		m_Zone.SetShape( MakeShape() );
		m_Zone.SetPose( GetStart() );
		m_World.UpdateCollider( &m_Zone );
	}
}

void QueryScene::RunQuery()
{
	const RigidTransform start     = GetStart();
	const Vec3           move      = GetHandlePosition( m_End ) - start.position;
	const Vec3           direction = NormalizeSafe( move, Vec3::V_Right );

	m_bHit = false;
	m_Touched.clear();
	const auto startTime = std::chrono::steady_clock::now();
	switch( m_Query )
	{
	case Query::Raycast:
		m_bHit = m_World.Raycast( Ray( start.position, direction ), move.Length(), m_Hit );
		break;
	case Query::ShapeCast:
		m_bHit = m_World.ShapeCast( MakeShape(), start, direction, move.Length(), m_Hit );
		break;
	case Query::Overlap:
		for( const Collider* collider : m_World.Overlap( MakeShape(), start ) )
		{
			m_Touched.push_back( collider );
		}
		break;
	case Query::Detect:
		for( const ColliderPair& pair : m_World.GetDetectedPairs() )
		{
			m_Touched.push_back( pair.first == &m_Zone ? pair.second : pair.first );
		}
		break;
	case Query::Count:
		break;
	}
	m_QueryTime = std::chrono::duration<float, std::milli>( std::chrono::steady_clock::now() - startTime ).count();

	if( m_bHit )
	{
		m_Touched.push_back( m_Hit.collider );
	}
}

void QueryScene::Update()
{
	UpdateZone();
	if( !m_bPaused )
	{
		// Note: Around the mesh, always facing it the same way
		const Vec3 turn( 0.0f, ToRadians( 20.0f ), 0.0f );
		for( const unique<Object>& object : m_Objects )
		{
			object->body.SetLinearVelocity( Cross( turn, object->body.GetCenter() ) );
			object->body.SetAngularVelocity( turn );
		}
		m_World.Update( m_World.GetStepTime() );
	}
	RunQuery();

	const ModelData& model = GetLabModel( LabModel::Suzanne );
	DrawLabModel( model, model.positions, IsTouched( m_Objects[0]->collider ) ? Color::V_Orange : Color::V_Gray );
	for( const unique<Object>& object : m_Objects )
	{
		DrawLabCollider( object->collider.GetShape(), object->collider.GetPose(), IsTouched( object->collider ) ? Color::V_Orange : Color::V_LightBlue );
	}

	const RigidTransform start = GetStart();
	const ColliderShape  shape = MakeShape();
	if( m_Query != Query::Raycast )
	{
		DrawLabCollider( shape, start, Color::V_White );
	}
	if( m_Query != Query::Raycast && m_Query != Query::ShapeCast )
		return;

	const Vec3 end       = GetHandlePosition( m_End );
	const Vec3 direction = NormalizeSafe( end - start.position, Vec3::V_Right );
	const Vec3 stop      = m_bHit ? start.position + direction * Scalar( m_Hit.distance ) : end;
	debugDraw::DrawLine( start.position, stop, Color::V_White, false );
	if( m_Query == Query::ShapeCast )
	{
		DrawLabCollider( shape, RigidTransform( stop, start.rotation ), m_bHit ? Color::V_Yellow : Color::V_White );
	}

	if( m_bHit )
	{
		debugDraw::DrawLine( stop, end, Color::V_Gray, false );
		debugDraw::DrawRay( Ray( m_Hit.point, m_Hit.normal ), 0.7f, Color::V_Yellow, false );
		DrawLabPoint( m_Hit.point, Color::V_Yellow );
	}
}

bool QueryScene::RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const
{
	return handle == m_Start && m_Query != Query::Raycast && RaycastLabCollider( MakeShape(), GetStart(), ray, outHit );
}

void QueryScene::DrawWindow()
{
	static const char* const kQueryNames[]    = { "Raycast", "Shape cast", "Overlap", "Detect" };
	static const char* const kQueryComments[] = {
	    "The first one the line meets, and where.",
	    "The first one the shape touches as it moves to End without turning, in yellow where it stops. Good for what is "
	    "too fast or too wide for a ray.",
	    "Every one the shape touches right now.",
	    "A collider of the world that detects the others instead of pushing them. It is told once when one starts touching it "
	    "and once when it stops.",
	};

	int query = static_cast<int>( m_Query );
	ImGui::Combo( "Query", &query, kQueryNames, static_cast<int>( Query::Count ) );
	m_Query = static_cast<Query>( query );
	ImGui::TextWrapped( "%s", kQueryComments[query] );
	if( m_Query != Query::Raycast )
	{
		EditLabColliderType( "Shape", m_Type );
	}
	ImGui::Checkbox( "Paused", &m_bPaused );

	ImGui::Separator();
	if( m_Query == Query::Detect )
	{
		ImGui::Text( "%llu touching, %d started, %d ended", m_Touched.size(), m_Zone.startedCount, m_Zone.endedCount );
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
