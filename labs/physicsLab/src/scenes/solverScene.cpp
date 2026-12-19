#include "solverScene.h"

#include "labEntities.h"

#include <components/colliderComponent.h>
#include <components/rigidBodyComponent.h>
#include <core/app.h>
#include <editor/debugDraw.h>
#include <editor/editorShell.h>
#include <math/conversions.h>
#include <math/vectorTransforms.h>
#include <physics/physicsWorld.h>
#include <scene/entity.h>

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

constexpr float kMeshSize = 5.0f;

constexpr float kRollingRadius = 0.5f;
constexpr float kRollingSpeed  = 3.0f;
constexpr float kRollingStart  = -9.0f;

RigidTransform MakePlace( float x, float y, float z = 0.0f )
{
	return RigidTransform( Vec3( x, y, z ), Quat::V_Identity );
}
} // namespace

const char* SolverScene::GetDescription() const
{
	return "The solver pushes at each contact point just enough to stop the bodies from getting closer, one point after "
	       "another, over a few substeps that each start from the impulses of the last.";
}

void SolverScene::Build()
{
	Clear();
	Add( AddLabBox( Vec3( 20.0f, 1.0f, 20.0f ), MakePlace( 0.0f, kFloorHeight - 0.5f ), BodyType::Static ) );
	switch( m_Setup )
	{
	case Setup::Stack:
		AddTower( 0.0f, m_StackHeight, 0.0f );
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
		AddShapes( m_PileCount, kFloorHeight + 1.0f, Shapes::Models );
		break;
	case Setup::Bounce:
		// Note: The bouncier of two counts, so the floor doesn't bounce
		m_Entities[0]->GetComponent<ColliderComponent>()->SetRestitution( 0.0f );
		for( int i = 0; i <= 5; ++i )
		{
			const Vec3 place( ( static_cast<float>( i ) - 2.5f ) * 1.5f, kFloorHeight + kBounceDrop + kBounceRadius, 0.0f );
			Add( AddLabSphere( kBounceRadius, RigidTransform( place, Quat::V_Identity ) ) ).GetComponent<ColliderComponent>()->SetRestitution( static_cast<float>( i ) * 0.2f );
		}
		break;
	case Setup::Slope: {
		constexpr int kCount   = 5;
		const Quat    rotation = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 25.0f ) );
		Entity&       slope    = Add( AddLabBox( Vec3( 12.0f, 0.4f, 8.0f ), RigidTransform( Vec3::V_Zero, rotation ), BodyType::Static ) );
		slope.GetComponent<ColliderComponent>()->SetFriction( 1.0f );

		// Note: Two colliders use the square root of both frictions multiplied, so against the slope it is just friction
		for( int i = 0; i < kCount; ++i )
		{
			const Vec3  place( 4.0f, 0.5f, ( static_cast<float>( i ) - 2.0f ) * 1.5f );
			Entity&     box      = Add( AddLabBox( Vec3( 1.0f, 0.6f, 1.0f ), RigidTransform( rotation.Rotate( place ), rotation ) ) );
			const float friction = static_cast<float>( i ) * 0.2f;
			box.GetComponent<ColliderComponent>()->SetFriction( friction * friction );
		}
		break;
	}
	case Setup::Cylinders:
		BuildCylinders();
		break;
	case Setup::Mesh:
		Add( AddLabMesh( "suzanne", kMeshSize, MakePlace( 0.0f, -1.0f ) ) );
		AddShapes( m_PileCount, 2.5f, Shapes::Simple );
		break;
	case Setup::Compounds:
		Add( AddLabMesh( "suzanne", kMeshSize, MakePlace( 0.0f, -1.0f ) ) );
		AddShapes( m_PileCount, 2.5f, Shapes::Compounds );
		break;
	case Setup::Locked:
		BuildLocked();
		break;
	case Setup::Rolling:
		BuildRolling();
		break;
	case Setup::Crowd:
		BuildCrowd();
		break;
	case Setup::Count:
		break;
	}
}

void SolverScene::AddTower( float x, int count, float speed )
{
	constexpr float kSize = 0.8f;
	for( int i = 0; i < count; ++i )
	{
		const Vec3 place( x, kFloorHeight + ( static_cast<float>( i ) + 0.5f ) * kSize, 0.0f );
		Entity&    box = Add( AddLabBox( Vec3( kSize, kSize, kSize ), RigidTransform( place, Quat::V_Identity ) ) );
		box.GetComponent<RigidBodyComponent>()->GetBody().SetLinearVelocity( Vec3( speed, 0.0f, 0.0f ) );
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

void SolverScene::BuildCylinders()
{
	constexpr float kAside      = 4.0f;
	constexpr int   kStackCount = 6;

	const auto addCylinder = [this]( float radius, float height, const Vec3& place, const Quat& rotation ) {
		Add( AddLabCylinder( radius, height, RigidTransform( place, rotation ) ) );
	};
	const Quat lying = GetQuatFromEuler( Vec3( 90.0f, 0.0f, 0.0f ) );
	addCylinder( 0.5f, 1.4f, Vec3( 3.0f, kFloorHeight + 0.7f, kAside ), Quat::V_Identity );
	addCylinder( 0.5f, 1.4f, Vec3( 0.0f, kFloorHeight + 0.5f, kAside ), lying );
	for( int i = 0; i < kStackCount; ++i )
	{
		addCylinder( 0.5f, 0.6f, Vec3( -3.0f, kFloorHeight + 0.3f + static_cast<float>( i ) * 0.6f, kAside ), Quat::V_Identity );
	}

	const Vec3 size( 8.0f, 0.4f, 7.0f );
	const Vec3 center( 5.0f, kFloorHeight + 1.0f, -2.0f );
	const Quat slope = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 15.0f ) );
	Add( AddLabBox( size, RigidTransform( center, slope ), BodyType::Static ) );
	for( int i = 0; i < 3; ++i )
	{
		const float radius = 0.25f + static_cast<float>( i ) * 0.2f;
		addCylinder( radius, 1.6f, center + slope.Rotate( Vec3( 3.0f, size.y * 0.5f + radius, ( static_cast<float>( i ) - 1.0f ) * 2.2f ) ), slope * lying );
	}
}

void SolverScene::BuildLocked()
{
	constexpr float kRadius     = 0.45f;
	constexpr float kBallRadius = 0.3f;
	constexpr float kSpacing    = 2.0f;

	// Note: A pair each with everything locked, with only Y free and with nothing locked, one straight and one leaning aside
	for( int i = 0; i < 6; ++i )
	{
		const bool  bLeans  = i % 2 == 1;
		const float aside   = ( static_cast<float>( i ) - 2.5f ) * kSpacing;
		const Quat  lean    = GetQuatFromEuler( Vec3( bLeans ? 30.0f : 0.0f, 0.0f, 0.0f ) );
		const float height  = kFloorHeight + kRadius + kRadius * lean.Rotate( Vec3::V_Up ).y;
		Entity&     capsule = Add( AddLabCapsule( kRadius, RigidTransform( Vec3( 0.0f, height, aside ), lean ) ) );
		capsule.GetComponent<RigidBodyComponent>()->SetLockedRotation( i < 4, i < 2, i < 4 );

		// Note: At its upper end, so it turns whatever can
		const Vec3 target = capsule.GetPosition() + lean.Rotate( Vec3( 0.0f, kRadius, 0.0f ) );
		Entity&    ball   = Add( AddLabSphere( kBallRadius, RigidTransform( target - Vec3( 5.0f, 0.0f, 0.0f ), Quat::V_Identity ) ) );
		ball.GetComponent<RigidBodyComponent>()->GetBody().SetLinearVelocity( Vec3( 8.0f, 2.0f, 0.0f ) );
	}
}

void SolverScene::BuildRolling()
{
	// Note: The largest of two counts, so the floor has none
	m_Entities[0]->GetComponent<ColliderComponent>()->SetRollingFriction( 0.0f );

	constexpr float kFrictions[] = { 0.0f, 0.02f, 0.03f, 0.05f, 0.1f };
	for( int i = 0; i < 5; ++i )
	{
		const Vec3 place( kRollingStart, kFloorHeight + kRollingRadius, ( static_cast<float>( i ) - 2.5f ) * 1.5f );
		Entity&    ball = Add( AddLabSphere( kRollingRadius, RigidTransform( place, Quat::V_Identity ) ) );
		ball.GetComponent<ColliderComponent>()->SetRollingFriction( kFrictions[i] );
		ball.GetComponent<RigidBodyComponent>()->GetBody().SetLinearVelocity( Vec3( kRollingSpeed, 0.0f, 0.0f ) );
		ball.GetComponent<RigidBodyComponent>()->GetBody().SetAngularVelocity( Vec3( 0.0f, 0.0f, -kRollingSpeed / kRollingRadius ) );
	}

	// Note: Spinning in place, one that goes on and one that stops
	for( int i = 0; i < 2; ++i )
	{
		const Vec3 place( static_cast<float>( i ) * 2.0f, kFloorHeight + kRollingRadius, 5.0f );
		Entity&    ball = Add( AddLabSphere( kRollingRadius, RigidTransform( place, Quat::V_Identity ) ) );
		ball.GetComponent<ColliderComponent>()->SetRollingFriction( i == 0 ? 0.0f : 0.01f );
		ball.GetComponent<RigidBodyComponent>()->GetBody().SetAngularVelocity( Vec3( 0.0f, 10.0f, 0.0f ) );
	}
}

void SolverScene::BuildCrowd()
{
	constexpr int   kAcross  = 5;
	constexpr float kSpacing = 3.6f;
	for( int i = 0; i < kAcross * kAcross; ++i )
	{
		const int  middle = kAcross / 2;
		const Vec3 place( static_cast<float>( i % kAcross - middle ) * kSpacing, kFloorHeight, static_cast<float>( i / kAcross - middle ) * kSpacing );
		if( i % 2 == 0 )
		{
			AddPyramid( place );
			continue;
		}

		// Note: Each one falls its own way
		const Quat turn    = GetQuatFromEuler( Vec3( 0.0f, static_cast<float>( i ) * 70.0f, 0.0f ) );
		Entity&    ragdoll = Add( AddLabRagdoll( RigidTransform( place, turn ) ) );
		ragdoll.GetComponent<RigidBodyComponent>()->SetVelocity( turn.Rotate( Vec3::V_Front ), Vec3::V_Zero );
	}
}

void SolverScene::AddPyramid( const Vec3& place )
{
	constexpr int   kRows = 4;
	constexpr float kSize = 0.5f;
	for( int row = 0; row < kRows; ++row )
	{
		const int count = kRows - row;
		for( int i = 0; i < count; ++i )
		{
			const Vec3 offset( ( static_cast<float>( i ) - static_cast<float>( count - 1 ) * 0.5f ) * kSize * 1.1f, ( static_cast<float>( row ) + 0.5f ) * kSize, 0.0f );
			Add( AddLabBox( Vec3( kSize, kSize, kSize ), RigidTransform( place + offset, Quat::V_Identity ) ) );
		}
	}
}

void SolverScene::DrawRollingEnds() const
{
	for( const Entity* entity : m_Entities )
	{
		const float friction = entity->GetComponent<ColliderComponent>()->GetCollider().GetRollingFriction();
		const float aside    = entity->GetPosition().z;
		if( friction == 0.0f || aside > 4.0f )
			continue;

		// Note: Where the energy of a solid ball that rolls is spent
		const float distance = 0.7f * kRollingSpeed * kRollingSpeed * kRollingRadius / ( friction * GetWorld().GetGravity().Length() );
		const Vec3  middle( kRollingStart + distance, kFloorHeight, aside );
		debugDraw::DrawLine( middle - Vec3( 0.0f, 0.0f, 0.5f ), middle + Vec3( 0.0f, 0.0f, 0.5f ), Color::V_Yellow );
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
		constexpr const char* kModels[]   = { "teapot", "suzanne", "bunny", "dragon" };
		constexpr const char* kHulls[]    = { "teapot_hull", "suzanne_hull", "bunny_hull", "dragon_hull" };
		constexpr const char* kInShapes[] = { "teapot_comp", "suzanne_comp", "bunny_comp", "dragon_hull" };
		return AddLabModel( kModels[index % 4], m_bInShapes ? kInShapes[index % 4] : kHulls[index % 4], kSize, pose );
	}
	if( shapes == Shapes::Compounds )
	{
		// Note: And a box as the fifth
		constexpr const char* kCompounds[] = { "table", "corner", "dumbbell", "hammer" };
		return index % 5 < 4 ? AddLabCompound( kCompounds[index % 5], pose ) : AddLabBox( Vec3( 0.6f, 0.5f, 0.5f ), pose );
	}

	// Note: Each row starts with the next one
	constexpr float        kShapeSize = 0.6f;
	constexpr ColliderType kTypes[]   = { ColliderType::Sphere, ColliderType::Box, ColliderType::Capsule, ColliderType::Cylinder };
	return AddLabShape( kTypes[( index + index / 4 ) % 4], kShapeSize, pose );
}

Entity& SolverScene::Add( Entity& entity )
{
	ColliderComponent* collider = entity.GetComponent<ColliderComponent>();
	collider->SetFriction( m_Friction );
	collider->SetRestitution( m_Restitution );
	collider->SetRollingFriction( m_RollingFriction );
	return Keep( entity );
}

void SolverScene::ThrowBall()
{
	constexpr float kMass   = 5.0f;
	constexpr float kRadius = 0.6f;

	RigidBodyComponent* ball = Add( AddLabSphere( kRadius, MakePlace( -8.0f, 0.0f ) ) ).GetComponent<RigidBodyComponent>();
	ball->SetMass( kMass );
	ball->GetBody().SetLinearVelocity( Vec3( 15.0f, 2.0f, 0.0f ) );
}

void SolverScene::Update()
{
	if( !ImGui::GetIO().WantCaptureKeyboard && ImGui::IsKeyPressed( ImGuiKey_R, false ) )
	{
		Build();
	}

	GetWorld().SetSolverSettings( m_SolverSettings );
	for( Entity* entity : m_Entities )
	{
		DrawLabEntity( *entity, GetView() );
	}
	if( m_bShowCentroids )
	{
		for( const Entity* entity : m_Entities )
		{
			if( const RigidBodyComponent* body = entity->GetComponent<RigidBodyComponent>() )
			{
				DrawLabPoint( body->GetCentroid(), Color::V_Orange );
			}
		}
	}
	if( m_Setup == Setup::Bounce )
	{
		// Note: Where the bottom of each ball should reach after its first bounce
		for( const Entity* entity : m_Entities )
		{
			if( entity->GetComponent<RigidBodyComponent>() == nullptr )
				continue;

			const float restitution = entity->GetComponent<ColliderComponent>()->GetCollider().GetRestitution();
			const Vec3  middle( entity->GetPosition().x, kFloorHeight + kBounceDrop * restitution * restitution, 0.0f );
			debugDraw::DrawLine( middle - Vec3( 0.5f, 0.0f, 0.0f ), middle + Vec3( 0.5f, 0.0f, 0.0f ), Color::V_Yellow );
		}
	}
	if( m_Setup == Setup::Rolling )
	{
		DrawRollingEnds();
	}
	DrawPhysicsWorld( App::GetEditor()->GetDebugDraw(), GetWorld(), m_DrawSettings );
}

void SolverScene::DrawWindow()
{
	static const char* const kSetupNames[]    = { "Stack", "Tower hit", "Pile", "Models' hulls", "Bounces", "Friction on a slope", "Cylinders", "Shapes over a mesh", "Compounds", "Locked rotation", "Rolling friction", "Crowd asleep" };
	static const char* const kSetupComments[] = {
	    "Each box carries all the ones above it. Up to about 15 stay still, and 20 sway until they fall. Without starting "
	    "from the last impulses even 10 fall.",
	    "A tower thrown at two others. The push goes through the near one to the far one. Without restitution they move on "
	    "together, and with more the far one takes most of the speed.",
	    "Many contacts at once, inside four walls. Boxes come to rest, and round shapes roll until something stops them or "
	    "their rolling friction does.",
	    "The colliders of the teapot, Suzanne, the bunny and the dragon, hulls of about 32 corners that touch with GJK and EPA. Most "
	    "roll a bit until they find a face to rest on.",
	    "Six balls with a restitution from 0 to 1. Each should come back up to its restitution squared times the drop, the "
	    "yellow lines. They end a bit under, as a hit is found once the ball is already inside the floor.",
	    "Five boxes whose friction against the slope goes from 0 to 0.8. It holds a box from the tangent of its angle, 0.47 "
	    "for these 25 degrees, so the first three slide, the one with the least the fastest, and the last two stay.",
	    "One standing, one lying and a stack, which all stay still. The three on the slope go at the same speed whatever their "
	    "size, two thirds of what they would without friction, and go on straight over the floor.",
	    "Shapes falling over a mesh that never moves. They touch its triangles, with a contact for each direction they are "
	    "touched from.",
	    "Tables, Ls, dumbbells and hammers made of several shapes, and boxes, falling on each other and over a mesh. Nothing touches "
	    "the gaps between their shapes, and a hammer turns around its head, where its weight is.",
	    "The same ball hits the top of six capsules, in pairs of a straight and a leaning one. The first pair can't turn, the second "
	    "only around Y, and the last one falls. What can't turn slides as far as the hit and its friction take it.",
	    "Five balls that roll at the same speed, with a rolling friction from 0 to 10 cm. Each stops at its yellow line, and the one "
	    "without any never does. Beside them two spin in place, and only the one with 1 cm stops.",
	    "Pyramids and ragdolls that fall asleep, darker, once they come to rest. Then they cost nearly nothing, and a click or a ball "
	    "only wakes the ones it hits.",
	};

	int setup = static_cast<int>( m_Setup );
	if( ImGui::Combo( "Setup", &setup, kSetupNames, static_cast<int>( Setup::Count ) ) )
	{
		m_Setup = static_cast<Setup>( setup );
		Build();
	}
	ImGui::TextWrapped( "%s", kSetupComments[static_cast<int>( m_Setup )] );

	// Note: Once the slider is let go, as starting again on every change while dragging never lets it run
	bool bStartAgain = false;
	if( m_Setup == Setup::Stack )
	{
		ImGui::SliderInt( "Boxes", &m_StackHeight, 1, 20 );
		bStartAgain = ImGui::IsItemDeactivatedAfterEdit();
	}
	else if( m_Setup == Setup::Towers )
	{
		ImGui::SliderFloat( "Speed", &m_TowerSpeed, 0.0f, 20.0f, "%.1f" );
		bStartAgain = ImGui::IsItemDeactivatedAfterEdit();
	}
	else if( m_Setup == Setup::Pile || m_Setup == Setup::Hulls || m_Setup == Setup::Mesh || m_Setup == Setup::Compounds )
	{
		ImGui::SliderInt( "Bodies", &m_PileCount, 1, 400 );
		bStartAgain = ImGui::IsItemDeactivatedAfterEdit();
		if( m_Setup == Setup::Hulls )
		{
			bStartAgain |= ImGui::Checkbox( "In several shapes", &m_bInShapes );
			ImGui::SetItemTooltip( "The teapot, Suzanne and the bunny cut in several hulls, closer to the model. The dragon has one" );
		}
	}

	// Note: These change the bodies as they are. The slope and the bounces set their own
	if( m_Setup != Setup::Slope && m_Setup != Setup::Bounce && ImGui::SliderFloat( "Friction", &m_Friction, 0.0f, 1.0f, "%.2f" ) )
	{
		for( Entity* entity : m_Entities )
		{
			entity->GetComponent<ColliderComponent>()->SetFriction( m_Friction );
		}
	}
	if( m_Setup != Setup::Bounce && ImGui::SliderFloat( "Restitution", &m_Restitution, 0.0f, 1.0f, "%.2f" ) )
	{
		for( Entity* entity : m_Entities )
		{
			entity->GetComponent<ColliderComponent>()->SetRestitution( m_Restitution );
		}
	}
	if( m_Setup != Setup::Rolling && ImGui::SliderFloat( "Rolling friction", &m_RollingFriction, 0.0f, 0.1f, "%.3f m" ) )
	{
		for( Entity* entity : m_Entities )
		{
			entity->GetComponent<ColliderComponent>()->SetRollingFriction( m_RollingFriction );
		}
	}

	if( ImGui::Button( "Start again (R)" ) || bStartAgain )
	{
		Build();
	}
	if( m_Setup == Setup::Stack || m_Setup == Setup::Pile || m_Setup == Setup::Hulls || m_Setup == Setup::Crowd )
	{
		ImGui::SameLine();
		if( ImGui::Button( "Throw a ball" ) )
		{
			ThrowBall();
		}
	}

	ImGui::SliderFloat( "Push", &m_Push, 0.0f, 20.0f, "%.1f kg m/s" );
	ImGui::TextWrapped( "Click a body to push it that hard where the click lands." );

	ImGui::SeparatorText( "Solver" );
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
	DrawPauseSettings();
	ImGui::Checkbox( "Show contacts", &m_DrawSettings.bContacts );
	ImGui::SameLine();
	ImGui::Checkbox( "Show trees", &m_DrawSettings.bTrees );
	ImGui::Checkbox( "Show centroids", &m_bShowCentroids );
	DrawSleepSettings( m_DrawSettings.bIslands );
	const std::vector<Contact>& contacts      = GetWorld().GetContacts();
	const u64                   touchingCount = std::count_if( contacts.begin(), contacts.end(), []( const Contact& contact ) { return contact.manifold.IsTouching(); } );
	ImGui::Text( "%llu contacts, %llu touching", contacts.size(), touchingCount );
	ImGui::Text( "Step %.3f ms", GetWorld().GetStepCost() );
}
