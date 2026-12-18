#include "queryScene.h"

#include "labColliders.h"
#include "labModels.h"

#include <editor/debugDraw.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/compoundCollider.h>
#include <physics/collider/meshCollider.h>
#include <physics/shapes/collisionMesh.h>

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <random>
#include <utility>

namespace
{
constexpr u32 kSimpleType   = 1u << 1;
constexpr u32 kDetailedType = 1u << 2;
} // namespace

QueryScene::QueryScene()
{
	m_Start                                 = AddHandle( "Start", Vec3( -5.0f, 1.5f, 1.5f ) );
	m_End                                   = AddHandle( "End", Vec3( 5.0f, -0.5f, 0.0f ) );
	GetHandle( m_Start ).transform.rotation = GetQuatFromEuler( Vec3( 20.0f, 30.0f, 0.0f ) );

	m_World.SetGravity( Vec3::V_Zero );
	AddObjects();
	AddCompound();
}

QueryScene::~QueryScene()
{
	if( m_Zone != nullptr )
	{
		m_World.RemoveCollider( m_Zone.get() );
	}
	m_World.RemoveCollider( m_Compound.get() );
	for( const unique<Object>& object : m_Objects )
	{
		m_World.RemoveCollider( object->collider.get() );
		m_World.RemoveBody( &object->body );
	}
}

const char* QueryScene::GetDescription() const
{
	return "What a world answers about the colliders in it, in orange. Move Start, and End for a ray.";
}

void QueryScene::AddObjects()
{
	const ModelData& model = GetLabModel( LabModel::Suzanne );
	m_Objects.push_back( new_unique<Object>() );
	m_Objects[0]->collider = new_unique<MeshCollider>( new_shared<CollisionMesh>( model.positions, model.indices ) );
	m_World.AddCollider( m_Objects[0]->collider.get() );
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
		object.collider = MakeLabCollider( static_cast<ColliderType>( i % 3 ), Vec3::V_One * Scalar( 0.8f ) );
		object.collider->SetBody( &object.body );
		m_World.AddBody( &object.body );
		m_World.AddCollider( object.collider.get() );
	}
}

void QueryScene::AddCompound()
{
	unique<HullCollider> detailed = MakeLabHull( LabModel::Dragon );
	const BoundingBox    bounds   = detailed->GetBounds();

	unique<CompoundCollider> compound = new_unique<CompoundCollider>();
	compound->AddPiece( new_unique<BoxCollider>( bounds.GetSize() * Scalar( 0.5f ) ), RigidTransform( bounds.GetCenter(), Quat::V_Identity ) );
	compound->AddPiece( std::move( detailed ) );

	CollisionFlags flags;
	flags.types = kSimpleType;
	compound->SetPieceFlags( 0, flags );
	flags.types = kDetailedType;
	compound->SetPieceFlags( 1, flags );

	m_Compound = std::move( compound );
	m_Compound->SetPose( RigidTransform( Vec3( -3.0f, 1.0f, 1.2f ), Quat::V_Identity ) );
	m_World.AddCollider( m_Compound.get() );
}

void QueryScene::DrawCompound() const
{
	for( u32 i = 0; i < m_Compound->GetPieceCount(); ++i )
	{
		const bool bTouched = IsTouched( *m_Compound ) && ( !m_bHit || m_Hit.piece == i );
		DrawLabCollider( m_Compound->GetPiece( i ), bTouched ? Color::V_Orange : Color::V_LightBlue );
	}
}

QueryFilter QueryScene::MakeFilter() const
{
	QueryFilter filter;
	if( m_Pieces != Pieces::All )
	{
		filter.types &= ~( m_Pieces == Pieces::Simple ? kDetailedType : kSimpleType );
	}
	return filter;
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

bool QueryScene::IsTouched( const Collider& collider ) const
{
	return std::find( m_Touched.begin(), m_Touched.end(), &collider ) != m_Touched.end();
}

void QueryScene::UpdateZone()
{
	const Vec3 scale = GetHandles()[m_Start].transform.scale;
	if( m_Zone != nullptr && ( m_Query != Query::Detect || m_Zone->GetType() != m_Type || !( scale == m_ZoneScale ) ) )
	{
		m_World.RemoveCollider( m_Zone.get() );
		m_Zone.reset();
	}

	if( m_Query != Query::Detect )
		return;

	if( m_Zone == nullptr )
	{
		m_Zone        = MakeCollider();
		m_ZoneScale   = scale;
		m_ZoneCounter = CollisionCounter();

		CollisionFlags flags;
		flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
		m_Zone->SetCollisionFlags( flags );
		m_Zone->SetListener( &m_ZoneCounter );
		m_World.AddCollider( m_Zone.get() );
	}
	m_Zone->SetPose( GetStart() );
	m_World.UpdateCollider( m_Zone.get() );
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
		m_bHit = m_World.Raycast( Ray( start.position, direction ), move.Length(), m_Hit, MakeFilter() );
		break;
	case Query::Overlap:
		for( const Collider* collider : m_World.Overlap( *MakeCollider(), MakeFilter() ) )
		{
			m_Touched.push_back( collider );
		}
		break;
	case Query::Detect:
		for( const ColliderPair& pair : m_World.GetDetectedPairs() )
		{
			m_Touched.push_back( pair.first == m_Zone.get() ? pair.second : pair.first );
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
			object->body.SetLinearVelocity( Cross( turn, object->body.GetCentroid() ) );
			object->body.SetAngularVelocity( turn );
		}
		m_World.Update( m_World.GetStepTime() );
	}
	RunQuery();

	const ModelData& model = GetLabModel( LabModel::Suzanne );
	DrawLabModel( model, model.positions, IsTouched( *m_Objects[0]->collider ) ? Color::V_Orange : Color::V_Gray );
	for( const unique<Object>& object : m_Objects )
	{
		DrawLabCollider( *object->collider, IsTouched( *object->collider ) ? Color::V_Orange : Color::V_LightBlue );
	}

	DrawCompound();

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
	if( m_Query != Query::Detect )
	{
		int pieces = static_cast<int>( m_Pieces );
		ImGui::Combo( "Pieces", &pieces, "All\0Simple\0Detailed\0" );
		m_Pieces = static_cast<Pieces>( pieces );
		ImGui::TextWrapped( "The compound has two pieces with a type each, the dragon's hull and a simple box around it. The query can "
		                    "look for only one of them." );
	}
	ImGui::Checkbox( "Paused", &m_bPaused );

	ImGui::Separator();
	if( m_Query == Query::Detect )
	{
		ImGui::Text( "%llu touching, %d started, %d ended", m_Touched.size(), m_ZoneCounter.startedCount, m_ZoneCounter.endedCount );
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
