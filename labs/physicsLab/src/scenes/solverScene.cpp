#include "solverScene.h"

#include <app/components/physicsComponent.h>
#include <app/scene/entity.h>
#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/physicsWorld.h>

#include <imgui.h>

#include <algorithm>
#include <random>
#include <vector>

namespace
{
constexpr float kFloorHeight = -3.0f;

// Note: From the bottom of each ball to the floor
constexpr float kBounceDrop   = 4.0f;
constexpr float kBounceRadius = 0.42f;

constexpr float kRollingRadius = 0.5f;
constexpr float kRollingSpeed  = 3.0f;
constexpr float kRollingStart  = -9.0f;

RigidTransform MakePlace( float x, float y, float z = 0.0f )
{
	return RigidTransform( Vec3( x, y, z ), Quat::V_Identity );
}
} // namespace

SolverScene::SolverScene()
{
	LabSetup& stack     = AddSetup( "Stack", "The boxes land one by one, and each carries all the ones above it." );
	stack.view.target   = Vec3( 0.0f, 1.0f, 0.0f );
	stack.view.distance = 13.0f;
	SetHelp( "Even 20 stay still. Without starting from the last impulses, in Details, 10 fall in a few seconds." );
	AddSetup( "Tower hit", "A tower thrown at two others." );
	SetHelp( "The push goes through the near one to the far one. Without restitution they move on together, and with more the far "
	         "one takes most of the speed." );
	AddSetup( "Pile", "Many contacts at once, inside four walls." );
	SetHelp( "Boxes come to rest, and round shapes roll until something stops them or their rolling friction does." );
	LabSetup& hulls     = AddSetup( "Models' hulls", "Each model collides with a hull of about 32 corners." );
	hulls.bWireframe    = true;
	hulls.bKeepsModels  = true;
	hulls.view.target   = Vec3( 0.0f, -2.0f, 0.0f );
	hulls.view.distance = 8.0f;
	SetHelp( "They are the colliders of the teapot, Suzanne, the bunny and the dragon, and touch with GJK and EPA. Most roll a bit "
	         "until they find a face to rest on." );
	AddSetup( "Bounces", "Each ball should come back up to its yellow line." );
	SetHelp( "Six balls with a restitution from 0 to 1, which come back up to their restitution squared times the drop. They end a "
	         "bit under, as a hit is found once the ball is already inside the floor." );
	AddSetup( "Friction on a slope", "The more friction a box has, the less it slides." );
	SetHelp( "The friction of the five boxes against the slope goes from 0 to 0.8. It holds a box from the tangent of its angle, "
	         "0.47 for these 25 degrees, so the first three slide and the last two stay." );
	LabSetup& rolling     = AddSetup( "Rolling friction", "Each ball should stop at its yellow line, and the cylinders all go at the same speed." );
	rolling.view.target   = Vec3( 0.0f, -3.0f, 1.0f );
	rolling.view.distance = 17.0f;
	rolling.view.pitch    = -40.0f;
	SetHelp( "Five balls that roll at the same speed, with a rolling friction from 0 to 10 cm. The one without any never stops. "
	         "Beside them two spin in place, and only the one with 1 cm stops. A cylinder rolls down a slope at two thirds of the "
	         "speed it would slide at without friction, whatever its size." );
	LabSetup& compounds     = AddSetup( "Compounds", "Bodies made of several shapes, inside four walls." );
	compounds.view.target   = Vec3( 0.0f, -2.0f, 0.0f );
	compounds.view.distance = 9.0f;
	SetHelp( "Tables, Ls, dumbbells and hammers, and also boxes. Nothing touches the gaps between their shapes, and a hammer turns "
	         "around its head, where its weight is." );
	LabSetup& locked     = AddSetup( "Locked rotation", "The same hit on three capsules. The orange can't turn, the green only around Y, and the blue is free." );
	locked.view.target   = Vec3( 0.0f, -2.0f, 0.0f );
	locked.view.distance = 10.0f;
	SetHelp( "The orange and the green are a straight one and a leaning one, with an arrow along each. The blue has no locks, so it falls. "
	         "What can't turn slides as far as the hit and its friction take it." );
}

void SolverScene::Build()
{
	Clear();
	Add( AddLabBox( Vec3( 20.0f, 1.0f, 20.0f ), MakePlace( 0.0f, kFloorHeight - 0.5f ), BodyType::Static ) );
	switch( GetOpenSetup() )
	{
	case Setup::Stack:
		AddTower( 0.0f, m_StackHeight, 0.0f, 0.15f );
		break;
	case Setup::Towers:
		AddTower( -4.0f, 4, m_TowerSpeed );
		AddTower( 0.0f, 4, 0.0f );
		AddTower( 0.8f, 4, 0.0f );
		break;
	case Setup::Pile:
		AddWalls();
		AddShapes( m_PileCount, kFloorHeight + 1.0f, Shapes::Simple );
		break;
	case Setup::Hulls:
		AddWalls();
		AddShapes( m_HullCount, kFloorHeight + 1.0f, Shapes::Models );
		break;
	case Setup::Bounce:
		// Note: Two colliders use the largest restitution of both, so the floor has none
		m_Entities[0]->GetComponent<PhysicsComponent>()->SetRestitution( 0.0f );
		for( int i = 0; i <= 5; ++i )
		{
			const Vec3 place( ( static_cast<float>( i ) - 2.5f ) * 1.5f, kFloorHeight + kBounceDrop + kBounceRadius, 0.0f );
			Add( AddLabSphere( kBounceRadius, RigidTransform( place, Quat::V_Identity ) ) ).GetComponent<PhysicsComponent>()->SetRestitution( static_cast<float>( i ) * 0.2f );
		}
		break;
	case Setup::Slope:
		BuildSlope();
		break;

	case Setup::Rolling:
		BuildRolling();
		break;
	case Setup::Compounds:
		AddWalls();
		AddShapes( m_CompoundCount, kFloorHeight + 1.0f, Shapes::Compounds );
		break;
	case Setup::Locked:
		BuildLocked();
		break;
	case Setup::Count:
		break;
	}
}

void SolverScene::AddTower( float x, int count, float speed, float space )
{
	constexpr float kSize = 0.8f;
	for( int i = 0; i < count; ++i )
	{
		const Vec3 place( x, kFloorHeight + ( static_cast<float>( i ) + 0.5f ) * kSize + static_cast<float>( i ) * space, 0.0f );
		Entity&    box = Add( AddLabBox( Vec3( kSize, kSize, kSize ), RigidTransform( place, Quat::V_Identity ) ) );
		box.GetActor()->SetLinearVelocity( Vec3( speed, 0.0f, 0.0f ) );
	}
}

void SolverScene::AddWalls()
{
	constexpr float kDistance = 5.0f;
	constexpr float kHeight   = 1.2f;
	constexpr float kWidth    = 0.4f;
	constexpr float kLength   = 2.0f * kDistance + kWidth;
	constexpr float kMiddle   = kFloorHeight + kHeight * 0.5f;
	for( u32 i = 0; i < 2; ++i )
	{
		const float side = i == 0 ? -kDistance : kDistance;
		Add( AddLabBox( Vec3( kWidth, kHeight, kLength ), MakePlace( side, kMiddle ), BodyType::Static ) );
		Add( AddLabBox( Vec3( kLength, kHeight, kWidth ), MakePlace( 0.0f, kMiddle, side ), BodyType::Static ) );
	}
}

void SolverScene::BuildSlope()
{
	constexpr int kCount   = 5;
	const Quat    rotation = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 25.0f ) );
	Entity&       slope    = Add( AddLabBox( Vec3( 12.0f, 0.4f, 8.0f ), RigidTransform( Vec3::V_Zero, rotation ), BodyType::Static ) );
	slope.GetComponent<PhysicsComponent>()->SetFriction( 1.0f );

	// Note: Two colliders use the square root of the product of their frictions. The slope has 1, so each box ends with friction
	for( int i = 0; i < kCount; ++i )
	{
		const Vec3  place( 4.0f, 0.5f, ( static_cast<float>( i ) - 2.0f ) * 1.5f );
		Entity&     box      = Add( AddLabBox( Vec3( 1.0f, 0.6f, 1.0f ), RigidTransform( rotation.Rotate( place ), rotation ) ) );
		const float friction = static_cast<float>( i ) * 0.2f;
		box.GetComponent<PhysicsComponent>()->SetFriction( friction * friction );
	}
}

void SolverScene::BuildLocked()
{
	constexpr float kRadius     = 0.45f;
	constexpr float kBallRadius = 0.3f;
	constexpr float kSpacing    = 2.0f;

	// Note: One with every axis locked, one with only Y free and one without locks
	const Quat    lean   = GetQuatFromEuler( Vec3( 30.0f, 0.0f, 0.0f ) );
	constexpr int kCount = 3;
	for( int i = 0; i < kCount; ++i )
	{
		const float aside   = ( static_cast<float>( i ) - static_cast<float>( kCount - 1 ) * 0.5f ) * kSpacing;
		const float height  = kFloorHeight + kRadius + kRadius * lean.Rotate( Vec3::V_Up ).y;
		Entity&     capsule = Add( AddLabCapsule( kRadius, RigidTransform( Vec3( 0.0f, height, aside ), lean ) ) );
		capsule.GetComponent<PhysicsComponent>()->SetLockedRotation( i < 2, i < 1, i < 2 );

		// Note: Pushes the upper end, so the capsules that can turn do it
		const Vec3 target = capsule.GetPosition() + lean.Rotate( Vec3( 0.0f, kRadius, 0.0f ) );
		Entity&    ball   = Add( AddLabSphere( kBallRadius, RigidTransform( target - Vec3( 5.0f, 0.0f, 0.0f ), Quat::V_Identity ) ) );
		ball.GetActor()->SetLinearVelocity( Vec3( 8.0f, 2.0f, 0.0f ) );
	}
}

void SolverScene::BuildRolling()
{
	// Note: Two colliders use the largest rolling friction of both, so the floor has none
	m_Entities[0]->GetComponent<PhysicsComponent>()->SetRollingFriction( 0.0f );

	constexpr float kFrictions[] = { 0.0f, 0.02f, 0.03f, 0.05f, 0.1f };
	for( int i = 0; i < 5; ++i )
	{
		const Vec3 place( kRollingStart, kFloorHeight + kRollingRadius, ( static_cast<float>( i ) - 2.5f ) * 1.4f );
		Entity&    ball = Add( AddLabSphere( kRollingRadius, RigidTransform( place, Quat::V_Identity ) ) );
		ball.GetComponent<PhysicsComponent>()->SetRollingFriction( kFrictions[i] );
		ball.GetActor()->SetLinearVelocity( Vec3( kRollingSpeed, 0.0f, 0.0f ) );
		ball.GetActor()->SetAngularVelocity( Vec3( 0.0f, 0.0f, -kRollingSpeed / kRollingRadius ) );
	}

	// Note: Two that spin in place. One keeps spinning and the other stops
	for( int i = 0; i < 2; ++i )
	{
		const Vec3 place( static_cast<float>( i ) * 2.0f, kFloorHeight + kRollingRadius, -6.0f );
		Entity&    ball = Add( AddLabSphere( kRollingRadius, RigidTransform( place, Quat::V_Identity ) ) );
		ball.GetComponent<PhysicsComponent>()->SetRollingFriction( i == 0 ? 0.0f : 0.01f );
		ball.GetActor()->SetAngularVelocity( Vec3( 0.0f, 10.0f, 0.0f ) );
	}
	AddRollingCylinders();
}

void SolverScene::AddRollingCylinders()
{
	constexpr float kLength = 1.4f;

	// Note: They roll the other way, down to a wall at the end of the floor
	const Vec3 size( 8.0f, 0.4f, 5.6f );
	const Vec3 center( 5.5f, kFloorHeight + 1.0f, 6.5f );
	const Quat slope = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 15.0f ) );
	const Quat lying = GetQuatFromEuler( Vec3( 90.0f, 0.0f, 0.0f ) );
	Add( AddLabBox( size, RigidTransform( center, slope ), BodyType::Static ) );
	Add( AddLabBox( Vec3( 0.4f, 1.0f, size.z ), MakePlace( -9.5f, kFloorHeight + 0.5f, center.z ), BodyType::Static ) );
	for( int i = 0; i < 3; ++i )
	{
		const float radius = 0.25f + static_cast<float>( i ) * 0.2f;
		const Vec3  place( 3.0f, size.y * 0.5f + radius, ( static_cast<float>( i ) - 1.0f ) * 1.8f );
		Add( AddLabCylinder( radius, kLength, RigidTransform( center + slope.Rotate( place ), slope * lying ) ) );
	}
}

void SolverScene::DrawRollingEnds() const
{
	for( const Entity* entity : m_Entities )
	{
		// Note: Only the five balls, without the two that spin and the cylinders
		const Collider& collider = entity->GetActor()->GetCollider();
		const float     friction = collider.GetRollingFriction();
		const float     aside    = entity->GetPosition().z;
		if( collider.GetType() != ColliderType::Sphere || friction == 0.0f || aside < -5.0f )
			continue;

		// Note: The distance where the friction has used up all the energy of a solid ball that rolls
		const float distance = 0.7f * kRollingSpeed * kRollingSpeed * kRollingRadius / ( friction * GetWorld().GetGravity().Length() );
		const Vec3  middle( kRollingStart + distance, kFloorHeight + 0.01f, aside );
		debugDraw::DrawLine( middle - Vec3( 0.0f, 0.0f, 0.5f ), middle + Vec3( 0.0f, 0.0f, 0.5f ), Color::V_Yellow );
	}
}

LabTint SolverScene::GetTint( u64 entity ) const
{
	// Note: After the floor, each capsule is followed by its ball, which stays blue
	if( GetOpenSetup() != Setup::Locked || entity % 2 == 0 )
		return LabTint::None;

	constexpr LabTint kTints[] = { LabTint::Orange, LabTint::Green, LabTint::None };
	return kTints[entity / 2];
}

void SolverScene::DrawLockedArrows() const
{
	constexpr float kLength = 1.5f;
	for( u64 i = 1; i < m_Entities.size(); i += 2 )
	{
		static const Color* const kColors[] = { &Color::V_Orange, &Color::V_Green, &Color::V_SkyBlue };

		const RigidTransform& pose = m_Entities[i]->GetActor()->GetInterpolatedPose();
		debugDraw::DrawRay( Ray( pose.position, pose.rotation.Rotate( Vec3::V_Up ) ), kLength, *kColors[i / 2], false );
	}
}

void SolverScene::AddShapes( int count, float height, Shapes shapes )
{
	constexpr int   kAcross  = 4;
	constexpr float kSpacing = 1.1f;

	std::mt19937                          random( 1 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	for( int i = 0; i < count; ++i )
	{
		const Vec3 place( static_cast<float>( i % kAcross ) - 1.5f, static_cast<float>( i / ( kAcross * kAcross ) ), static_cast<float>( i / kAcross % kAcross ) - 1.5f );
		const Vec3 euler = Vec3( unit( random ), unit( random ), unit( random ) ) * Scalar( 180.0f );

		Add( AddShape( i, shapes, RigidTransform( Vec3( 0.0f, height, 0.0f ) + place * Scalar( kSpacing ), GetQuatFromEuler( euler ) ) ) );
	}
}

Entity& SolverScene::AddShape( int index, Shapes shapes, const RigidTransform& pose )
{
	if( shapes == Shapes::Models )
	{
		constexpr float       kSize       = 0.84f;
		constexpr const char* kModels[]   = { "teapot", "suzanne", "bunny_low", "dragon_low" };
		constexpr const char* kHulls[]    = { "teapot_hull", "suzanne_hull", "bunny_hull", "dragon_hull" };
		constexpr const char* kInShapes[] = { "teapot_comp", "suzanne_comp", "bunny_comp", "dragon_hull" };
		return AddLabModel( kModels[index % 4], m_bInShapes ? kInShapes[index % 4] : kHulls[index % 4], kSize, pose );
	}
	if( shapes == Shapes::Compounds )
	{
		// Note: The fifth shape is a box
		constexpr const char* kCompounds[] = { "table", "corner", "dumbbell", "hammer" };
		return index % 5 < 4 ? AddLabCompound( kCompounds[index % 5], pose ) : AddLabBox( Vec3( 0.6f, 0.5f, 0.5f ), pose );
	}

	// Note: Each row starts with a different shape
	constexpr float        kShapeSize = 0.6f;
	constexpr ColliderType kTypes[]   = { ColliderType::Sphere, ColliderType::Box, ColliderType::Capsule, ColliderType::Cylinder };
	return AddLabShape( kTypes[( index + index / 4 ) % 4], kShapeSize, pose );
}

Entity& SolverScene::Add( Entity& entity )
{
	PhysicsComponent* physics = entity.GetComponent<PhysicsComponent>();
	physics->SetFriction( m_Friction );
	physics->SetRestitution( m_Restitution );
	physics->SetRollingFriction( m_RollingFriction );
	return Keep( entity );
}

void SolverScene::ThrowBall()
{
	constexpr float kMass   = 5.0f;
	constexpr float kRadius = 0.6f;

	Entity& ball = Add( AddLabSphere( kRadius, MakePlace( -8.0f, 0.0f ) ) );
	ball.GetComponent<PhysicsComponent>()->SetMass( kMass );
	ball.GetActor()->SetLinearVelocity( Vec3( 15.0f, 2.0f, 0.0f ) );
}

void SolverScene::Update()
{
	GetWorld().SetSolverSettings( m_SolverSettings );
	for( u64 i = 0; i < m_Entities.size(); ++i )
	{
		DrawLabEntity( *m_Entities[i], GetLook(), GetTint( i ) );
	}
	if( m_bShowCentroids )
	{
		for( const Entity* entity : m_Entities )
		{
			const PhysicsActor& actor = *entity->GetActor();
			if( actor.GetBodyType() != BodyType::Static )
			{
				DrawLabPoint( actor.GetCentroid(), Color::V_Orange );
			}
		}
	}
	if( GetOpenSetup() == Setup::Bounce )
	{
		// Note: Draws the height that the bottom of each ball should reach after its first bounce
		for( const Entity* entity : m_Entities )
		{
			const PhysicsActor& actor = *entity->GetActor();
			if( actor.GetBodyType() == BodyType::Static )
				continue;

			const float restitution = actor.GetCollider().GetRestitution();
			const Vec3  middle( entity->GetPosition().x, kFloorHeight + kBounceDrop * restitution * restitution, 0.0f );
			debugDraw::DrawLine( middle - Vec3( 0.5f, 0.0f, 0.0f ), middle + Vec3( 0.5f, 0.0f, 0.0f ), Color::V_Yellow );
		}
	}
	if( GetOpenSetup() == Setup::Rolling )
	{
		DrawRollingEnds();
	}
	if( GetOpenSetup() == Setup::Locked )
	{
		DrawLockedArrows();
	}
	GetWorld().Editor_DebugDraw( m_DrawSettings );
}

void SolverScene::DrawWindow()
{
	const Setup setup = GetOpenSetup();

	// Note: Starts again when the slider is released. Doing it on every change would never let the scene run while dragging
	bool bStartAgain = false;
	if( setup == Setup::Stack )
	{
		ImGui::SliderInt( "Boxes", &m_StackHeight, 1, 20 );
		bStartAgain = ImGui::IsItemDeactivatedAfterEdit();
	}
	else if( setup == Setup::Towers )
	{
		ImGui::SliderFloat( "Speed", &m_TowerSpeed, 0.0f, 20.0f, "%.1f" );
		bStartAgain = ImGui::IsItemDeactivatedAfterEdit();
	}
	else if( setup == Setup::Pile || setup == Setup::Hulls || setup == Setup::Compounds )
	{
		int* count = &m_PileCount;
		if( setup == Setup::Hulls )
		{
			count = &m_HullCount;
		}
		else if( setup == Setup::Compounds )
		{
			count = &m_CompoundCount;
		}
		ImGui::SliderInt( "Bodies", count, 1, 400 );
		bStartAgain = ImGui::IsItemDeactivatedAfterEdit();
		if( setup == Setup::Hulls )
		{
			bStartAgain |= ImGui::Checkbox( "In several shapes", &m_bInShapes );
			ImGui::SetItemTooltip( "The teapot, Suzanne and the bunny cut in several hulls, closer to the model. The dragon has one" );
		}
	}

	// Note: These sliders change the bodies without starting again. The slope and bounce setups set their own values
	if( setup != Setup::Slope && setup != Setup::Bounce && ImGui::SliderFloat( "Friction", &m_Friction, 0.0f, 1.0f, "%.2f" ) )
	{
		for( Entity* entity : m_Entities )
		{
			entity->GetComponent<PhysicsComponent>()->SetFriction( m_Friction );
		}
	}
	if( setup != Setup::Bounce && ImGui::SliderFloat( "Restitution", &m_Restitution, 0.0f, 1.0f, "%.2f" ) )
	{
		for( Entity* entity : m_Entities )
		{
			entity->GetComponent<PhysicsComponent>()->SetRestitution( m_Restitution );
		}
	}
	if( setup != Setup::Rolling && ImGui::SliderFloat( "Rolling friction", &m_RollingFriction, 0.0f, 0.1f, "%.3f m" ) )
	{
		for( Entity* entity : m_Entities )
		{
			entity->GetComponent<PhysicsComponent>()->SetRollingFriction( m_RollingFriction );
		}
	}

	if( ImGui::Button( "Start again (F5)" ) || bStartAgain )
	{
		Build();
	}
	if( setup == Setup::Stack || setup == Setup::Pile || setup == Setup::Hulls )
	{
		ImGui::SameLine();
		if( ImGui::Button( "Throw a ball" ) )
		{
			ThrowBall();
		}
	}

	ImGui::SliderFloat( "Push", &m_Push, 0.0f, 20.0f, "%.1f kg m/s" );
	ImGui::SetItemTooltip( "Click a body to push it that hard where the click lands" );

	DrawPauseSettings();
}

void SolverScene::DrawDetails()
{
	int substeps = static_cast<int>( m_SolverSettings.substeps );
	if( ImGui::SliderInt( "Substeps", &substeps, 1, 16, "%d", ImGuiSliderFlags_AlwaysClamp ) )
	{
		m_SolverSettings.substeps = static_cast<u32>( substeps );
	}
	int pushIterations = static_cast<int>( m_SolverSettings.pushIterations );
	if( ImGui::SliderInt( "Push iterations", &pushIterations, 1, 8, "%d", ImGuiSliderFlags_AlwaysClamp ) )
	{
		m_SolverSettings.pushIterations = static_cast<u32>( pushIterations );
	}
	int relaxIterations = static_cast<int>( m_SolverSettings.relaxIterations );
	if( ImGui::SliderInt( "Relax iterations", &relaxIterations, 1, 8, "%d", ImGuiSliderFlags_AlwaysClamp ) )
	{
		m_SolverSettings.relaxIterations = static_cast<u32>( relaxIterations );
	}
	ImGui::Checkbox( "Start from the last impulses", &m_SolverSettings.bWarmStart );

	ImGui::Separator();
	ImGui::Checkbox( "Show contacts", &m_DrawSettings.bContacts );
	ImGui::SameLine();
	ImGui::Checkbox( "Show trees", &m_DrawSettings.bTrees );
	ImGui::Checkbox( "Show centroids", &m_bShowCentroids );
	DrawSleepSettings( m_DrawSettings.bIslands );
	const std::vector<Contact>& contacts      = GetWorld().GetContacts();
	const u64                   touchingCount = std::count_if( contacts.begin(), contacts.end(), []( const Contact& contact ) { return contact.manifold.IsTouching(); } );
	ImGui::Text( "%llu contacts, %llu touching", contacts.size(), touchingCount );
	ImGui::Text( "Step %.3f ms", GetWorld().Editor_GetStepCost() );
}
