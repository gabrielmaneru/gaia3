#include "contactWorldScene.h"

#include "labColliders.h"
#include "labModels.h"

#include <editor/debugDraw.h>
#include <math/conversions.h>
#include <math/vectorTransforms.h>
#include <physics/collider/meshCollider.h>
#include <physics/shapes/collisionMesh.h>

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <math.h>
#include <random>

namespace
{
// Note: The room the bodies start and stay in, from its center
constexpr float kRoom = 4.0f;
} // namespace

ContactWorldScene::ContactWorldScene()
{
	m_World.SetGravity( Vec3::V_Zero );
	Build();
}

ContactWorldScene::~ContactWorldScene()
{
	Clear();
}

const char* ContactWorldScene::GetDescription() const
{
	return "Bodies drifting around a static mesh. Every step the world finds the pairs whose boxes overlap through its "
	       "trees, then the contacts of those that really touch, drawn in orange. They "
	       "bounce without losing speed, so they keep drifting.";
}

void ContactWorldScene::Build()
{
	Clear();

	m_Objects.push_back( new_unique<Object>() );
	const ModelData& model = GetLabModel( LabModel::Suzanne );
	m_Objects[0]->collider = new_unique<MeshCollider>( new_shared<CollisionMesh>( model.positions, model.indices ) );
	m_World.AddCollider( m_Objects[0]->collider.get() );

	std::mt19937                          random( 1 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	auto                                  makeVector = [&]() { return Vec3( unit( random ), unit( random ), unit( random ) ); };
	for( int i = 0; i < m_Count; ++i )
	{
		m_Objects.push_back( new_unique<Object>() );
		Object& object = *m_Objects.back();
		object.body.Place( RigidTransform( makeVector() * Scalar( kRoom ), GetQuatFromEuler( makeVector() * Scalar( 180.0f ) ) ) );
		object.body.SetLinearVelocity( makeVector() );
		object.body.SetAngularVelocity( makeVector() );

		const float size = 0.8f + 0.3f * unit( random );
		object.collider  = MakeLabCollider( static_cast<ColliderType>( i % 3 ), Vec3( size, size, size ) );
		object.collider->SetFriction( 0.0f );
		object.collider->SetRestitution( 1.0f );
		object.collider->SetBody( &object.body );
		m_World.AddBody( &object.body );
		m_World.AddCollider( object.collider.get() );
	}
}

void ContactWorldScene::Clear()
{
	for( const unique<Object>& object : m_Objects )
	{
		m_World.RemoveCollider( object->collider.get() );
		m_World.RemoveBody( &object->body );
	}
	m_Objects.clear();
	m_World.Reset();
}

void ContactWorldScene::KeepInside()
{
	for( const unique<Object>& object : m_Objects )
	{
		const Vec3 center   = object->body.GetCentroid();
		Vec3       velocity = object->body.GetLinearVelocity();
		for( int axis = 0; axis < 3; ++axis )
		{
			if( fabsf( center[axis] ) > kRoom && center[axis] * velocity[axis] > 0.0f )
			{
				velocity[axis] = -velocity[axis];
			}
		}
		object->body.SetLinearVelocity( velocity );
	}
}

void ContactWorldScene::Update()
{
	if( !m_bPaused )
	{
		KeepInside();

		const auto start = std::chrono::steady_clock::now();
		m_World.Update( m_World.GetStepTime() );
		m_StepTime = std::chrono::duration<float, std::milli>( std::chrono::steady_clock::now() - start ).count();
	}

	const ModelData& model = GetLabModel( LabModel::Suzanne );
	DrawLabModel( model, model.positions, Color::V_Gray );

	auto isTouching = [this]( const Collider& collider ) {
		const std::vector<Contact>& contacts = m_World.GetContacts();
		return std::any_of( contacts.begin(), contacts.end(), [&collider]( const Contact& contact ) { return ( contact.first == &collider || contact.second == &collider ) && contact.manifold.IsTouching(); } );
	};
	for( const unique<Object>& object : m_Objects )
	{
		DrawLabCollider( *object->collider, isTouching( *object->collider ) ? Color::V_Orange : Color::V_LightBlue );
	}

	if( m_bShowPairs )
	{
		for( const ColliderPair& pair : m_World.GetPairs() )
		{
			debugDraw::DrawLine( pair.first->GetPose().position, pair.second->GetPose().position, Color::V_Green, false );
		}
	}
	for( const Contact& contact : m_World.GetContacts() )
	{
		DrawLabContacts( contact.manifold );
	}
}

void ContactWorldScene::DrawWindow()
{
	if( ImGui::SliderInt( "Bodies", &m_Count, 2, 400 ) )
	{
		Build();
	}
	ImGui::Checkbox( "Paused", &m_bPaused );
	ImGui::SameLine();
	ImGui::Checkbox( "Show pairs", &m_bShowPairs );

	const std::vector<Contact>& contacts      = m_World.GetContacts();
	const u64                   touchingCount = std::count_if( contacts.begin(), contacts.end(), []( const Contact& contact ) { return contact.manifold.IsTouching(); } );
	ImGui::Text( "%llu pairs near, %llu contacts, %llu touching", m_World.GetPairs().size(), contacts.size(), touchingCount );
	ImGui::Text( "Step %.3f ms", m_StepTime );
}
