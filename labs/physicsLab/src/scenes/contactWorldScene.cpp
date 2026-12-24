#include "contactWorldScene.h"

#include "labEntities.h"

#include <app/scene/entity.h>
#include <core/editor/debugDraw.h>
#include <core/physics/physicsActor.h>
#include <core/physics/physicsWorld.h>
#include <core/utils/containers.h>

#include <imgui.h>

#include <algorithm>
#include <vector>

ContactWorldScene::ContactWorldScene()
{
	AddSetup( GetName(), "Bodies that drift around and bounce. The ones that touch are orange." ).view.distance = 15.0f;
	SetHelp( "Every step the world finds the pairs whose boxes overlap through its trees, and then the contacts of those that really "
	         "touch. They bounce without losing speed, so they keep drifting." );
}

void ContactWorldScene::Build()
{
	constexpr float kMeshSize = 2.66f;

	Clear();
	m_MarkedTimes.clear();
	Keep( AddLabMesh( "suzanne", kMeshSize, RigidTransform() ) );

	AddDrifting( m_Count );
}

void ContactWorldScene::Update()
{
	UpdateRoom();

	std::vector<const RigidBody*> touching;
	for( const Contact& contact : GetWorld().GetContacts() )
	{
		contact.manifold.Transformed( contact.first->GetActor()->GetInterpolatedBodyPose( contact.first->GetIndex() ) ).Editor_DebugDraw();
		if( contact.manifold.IsTouching() )
		{
			touching.push_back( contact.first );
			touching.push_back( contact.second );
		}
	}

	// Note: They bounce in one step, too short to see, so the color stays for a while. The mesh is nearly always touched, so it stays gray
	constexpr float kMarkedTime = 0.4f;
	m_MarkedTimes.resize( m_Entities.size(), 0.0f );
	for( u64 i = 0; i < m_Entities.size(); ++i )
	{
		const PhysicsActor& actor = *m_Entities[i]->GetActor();
		m_MarkedTimes[i]          = Contains( touching, &actor.GetBody() ) ? kMarkedTime : m_MarkedTimes[i] - GetFrameTime();
		const bool bMarked        = m_MarkedTimes[i] > 0.0f && actor.GetBodyType() != BodyType::Static;
		DrawLabEntity( *m_Entities[i], GetLook(), bMarked ? LabTint::Orange : LabTint::None );
	}

	if( ShowsDetails() && m_bShowPairs )
	{
		for( const ActorPair& pair : GetWorld().GetPairs() )
		{
			debugDraw::DrawLine( pair.first->GetPose().position, pair.second->GetPose().position, Color::V_Green, false );
		}
	}
}

void ContactWorldScene::DrawWindow()
{
	if( ImGui::SliderInt( "Bodies", &m_Count, 2, 400 ) )
	{
		Build();
	}
	DrawPauseSettings();
}

void ContactWorldScene::DrawDetails()
{
	ImGui::Checkbox( "Show pairs", &m_bShowPairs );

	const std::vector<Contact>& contacts      = GetWorld().GetContacts();
	const u64                   touchingCount = std::count_if( contacts.begin(), contacts.end(), []( const Contact& contact ) { return contact.manifold.IsTouching(); } );
	ImGui::Text( "%llu pairs near, %llu contacts, %llu touching", GetWorld().GetPairs().size(), contacts.size(), touchingCount );
	ImGui::Text( "Step %.3f ms", GetWorld().Editor_GetStepCost() );
}
