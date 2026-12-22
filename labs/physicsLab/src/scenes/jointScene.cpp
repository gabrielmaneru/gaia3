#include "jointScene.h"

#include "labEntities.h"

#include <components/physicsComponent.h>
#include <core/app.h>
#include <editor/editorShell.h>
#include <editor/physicsDraw.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/physicsWorld.h>
#include <scene/entity.h>

#include <imgui.h>

#include <math.h>

namespace
{
constexpr float kFloorHeight = -3.0f;
constexpr float kTop         = 2.0f;
} // namespace

const char* JointScene::GetDescription() const
{
	return "A ball joint holds a point of two bodies together, and can limit how far one leans and turns from the other. A hinge "
	       "only lets it turn around an axis, and a spring holds two points at a distance. The "
	       "white lines go from each body's center to its joint, and the orange one shows what it can't hold.";
}

void JointScene::Build()
{
	constexpr float kBallRadius = 0.3f;

	Clear();
	Keep( AddLabBox( Vec3( 20.0f, 1.0f, 20.0f ), RigidTransform( Vec3( 0.0f, kFloorHeight - 0.5f, 0.0f ), Quat::V_Identity ), BodyType::Static ) );
	switch( m_Setup )
	{
	case Setup::Pendulum:
		// Note: Of different lengths, let go from the same angle
		for( int i = 0; i < 5; ++i )
		{
			const float   length = 1.0f + static_cast<float>( i ) * 0.75f;
			const Vec3    top( 0.0f, kTop, ( static_cast<float>( i ) - 2.0f ) * 1.2f );
			const Quat    turn  = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 40.0f ) );
			const Vec3    place = top + turn.Rotate( Vec3( 0.0f, -length, 0.0f ) );
			PhysicsActor& ball  = AddMoving( AddLabSphere( kBallRadius, RigidTransform( place, turn ) ), 1.0f );
			AddBall( nullptr, ball, RigidTransform( top, Quat::V_Identity ) );
		}
		break;
	case Setup::Chain: {
		const Vec3                       top( 0.0f, kTop, 0.0f );
		const std::vector<PhysicsActor*> links = AddChain( top, Vec3::V_Right, m_LinkCount );
		AddBall( nullptr, *links.front(), RigidTransform( top, links.front()->GetPose().rotation ) );

		const Vec3    end  = links.back()->GetPose().position + Vec3( 0.2f, 0.0f, 0.0f );
		PhysicsActor& ball = AddMoving( AddLabSphere( kBallRadius, RigidTransform( end + Vec3( kBallRadius, 0.0f, 0.0f ), Quat::V_Identity ) ), m_Weight );
		AddBall( links.back(), ball, RigidTransform( end, Quat::V_Identity ) );
		break;
	}
	case Setup::FallingChain:
		// Note: With a push at its top, or it would stay standing
		AddChain( Vec3( 0.0f, kFloorHeight + 0.5f, 0.0f ), Vec3::V_Up, m_LinkCount ).back()->SetLinearVelocity( Vec3( 1.0f, 0.0f, 0.5f ) );
		break;
	case Setup::Arm:
		BuildArm();
		break;
	case Setup::Door:
		BuildDoor();
		break;
	case Setup::Ragdoll:
		BuildStairs();
		break;
	case Setup::Springs:
		BuildSprings();
		break;
	case Setup::Platform:
		BuildPlatform();
		break;
	case Setup::Table:
		BuildTable();
		break;
	case Setup::Count:
		break;
	}
}

void JointScene::Clear()
{
	EntityScene::Clear();
	m_Ragdoll = nullptr;
	m_Balls.clear();
	m_Springs.clear();
	m_Door  = nullptr;
	m_Table = nullptr;
	m_Crane = nullptr;
}

std::vector<PhysicsActor*> JointScene::AddChain( const Vec3& start, const Vec3& direction, int linkCount )
{
	constexpr float kLinkLength = 0.4f;
	constexpr float kRadius     = kLinkLength * 0.25f;
	constexpr float kLinkMass   = 1.0f;

	// Note: Its links are along Y, like a capsule
	const Quat                 turn = GetQuatFromRotationVector( Cross( Vec3::V_Up, direction ) * Scalar( kPi * 0.5f ) );
	std::vector<PhysicsActor*> links;
	Vec3                       place = start;
	for( int i = 0; i < linkCount; ++i )
	{
		PhysicsActor& link = AddMoving( AddLabCapsule( kRadius, RigidTransform( place + direction * Scalar( kLinkLength * 0.5f ), turn ) ), kLinkMass );
		if( !links.empty() )
		{
			AddBall( links.back(), link, RigidTransform( place, turn ) );
		}
		links.push_back( &link );
		place += direction * Scalar( kLinkLength );
	}
	return links;
}

void JointScene::BuildArm()
{
	constexpr float kMass = 2.0f;

	const Vec3    shoulder( 0.0f, kTop, 0.0f );
	PhysicsActor& arm = AddMoving( AddLabBox( Vec3( 0.5f, 2.0f, 0.2f ), RigidTransform( shoulder - Vec3( 0.0f, 1.0f, 0.0f ), Quat::V_Identity ) ), kMass );
	AddBall( nullptr, arm, RigidTransform( shoulder, Quat::V_Identity ) );
	UpdateArm();
}

void JointScene::UpdateArm()
{
	BallJoint&     joint = *m_Balls.front();
	RigidTransform frame = joint.GetFirstFrame();
	frame.rotation       = GetQuatFromEuler( Vec3( 0.0f, 0.0f, m_ConeLean ) );
	joint.SetFirstFrame( frame );
	joint.SetCone( ToRadians( m_Cone ) );
	joint.SetTwist( ToRadians( m_LowestTwist ), ToRadians( m_HighestTwist ) );
	joint.SetFriction( m_Friction );
}

void JointScene::BuildDoor()
{
	constexpr float kMass = 20.0f;
	const Vec3      halfSize( 0.5f, 1.0f, 0.03f );

	// Note: Standing over the floor, with its hinges at its left
	const Vec3    side( -halfSize.x, kFloorHeight + halfSize.y + 0.1f, 0.0f );
	PhysicsActor& door = AddMoving( AddLabBox( halfSize * Scalar( 2.0f ), RigidTransform( side + Vec3( halfSize.x, 0.0f, 0.0f ), Quat::V_Identity ) ), kMass );
	m_Door             = &door.AddJoint( new_unique<HingeJoint>( nullptr, 0, &door, 0, RigidTransform( Vec3( -halfSize.x, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) ) );
	UpdateDoor();
}

void JointScene::UpdateDoor()
{
	m_Door->SetRange( ToRadians( m_LowestAngle ), ToRadians( m_HighestAngle ) );
	m_Door->SetFriction( m_DoorFriction );
	m_Door->SetMotor( ToRadians( m_MotorSpeed ), m_MotorTorque );
}

SpringJoint& JointScene::AddSpring( PhysicsActor& actor, const Vec3& onWorld, const Vec3& onBody )
{
	const RigidTransform toActor = Inverse( actor.GetPose() );
	m_Springs.push_back( &actor.AddJoint( new_unique<SpringJoint>( nullptr, 0, &actor, 0, TransformPoint( toActor, onWorld ), TransformPoint( toActor, onBody ) ) ) );
	return *m_Springs.back();
}

void JointScene::BuildSprings()
{
	constexpr int   kCount   = 4;
	constexpr float kSize    = 0.4f;
	constexpr float kLength  = 1.5f;
	constexpr float kSpacing = 1.2f;

	const float frequencies[kCount] = { 0.5f, 1.0f, 2.0f, 4.0f };
	const float dampings[kCount]    = { 0.0f, 0.1f, 0.3f, 1.0f };
	for( int i = 0; i < kCount; ++i )
	{
		const float x = ( static_cast<float>( i ) - 1.5f ) * kSpacing;
		for( const bool bDamped : { false, true } )
		{
			const Vec3    top( x, kTop, bDamped ? kSpacing : -kSpacing );
			const Vec3    bottom = top - Vec3( 0.0f, kLength, 0.0f );
			PhysicsActor& weight = AddMoving( AddLabBox( Vec3::V_One * Scalar( kSize ), RigidTransform( bottom - Vec3( 0.0f, kSize * 0.5f, 0.0f ), Quat::V_Identity ) ), 1.0f );
			AddSpring( weight, top, bottom ).SetSpring( bDamped ? 1.0f : frequencies[i], bDamped ? dampings[i] : 0.0f );
		}
	}
}

void JointScene::BuildPlatform()
{
	constexpr float kMass   = 200.0f;
	constexpr float kLength = 1.0f;
	constexpr float kHeight = 1.0f;
	const Vec3      halfSize( 1.5f, 0.1f, 1.0f );
	const Vec3      center( 0.0f, kFloorHeight + kHeight, 0.0f );

	// Note: Standing on them it would tip over, as a spring only holds along itself
	PhysicsActor& platform = AddMoving( AddLabBox( halfSize * Scalar( 2.0f ), RigidTransform( center, Quat::V_Identity ) ), kMass );
	for( const float x : { -halfSize.x, halfSize.x } )
	{
		for( const float z : { -halfSize.z, halfSize.z } )
		{
			AddSpring( platform, center + Vec3( x * 1.3f, halfSize.y + kLength, z * 1.3f ), center + Vec3( x * 0.9f, halfSize.y, z * 0.9f ) );
		}
	}
	UpdatePlatform();
	AddMoving( AddLabSphere( 0.3f, RigidTransform( center + Vec3( 0.8f, 2.0f, 0.3f ), Quat::V_Identity ) ), kMass * 0.1f );
}

void JointScene::UpdatePlatform()
{
	for( SpringJoint* spring : m_Springs )
	{
		spring->SetSpring( m_Frequency, m_Damping );
		spring->SetRange( 0.0f, m_Longest );
	}
}

void JointScene::BuildTable()
{
	constexpr float kMass   = 20.0f;
	constexpr int   kLinks  = 4;
	constexpr float kLength = 1.6f;

	// Note: From the table's center to the top of it, over a leg
	const Vec3 corner( 0.35f, 0.3f, 0.25f );
	const Vec3 center( 0.0f, kTop - kLength - corner.y, 0.0f );

	if( m_bHasCrane )
	{
		const Vec3 size( 1.0f, 0.2f, 0.8f );
		m_Crane = Keep( AddLabBox( size, RigidTransform( Vec3( 0.0f, kTop + size.y * 0.5f, 0.0f ), Quat::V_Identity ), BodyType::Kinematic ) ).GetActor();
	}
	m_Table = &AddMoving( AddLabCompound( "table", RigidTransform( center, Quat::V_Identity ) ), kMass );
	for( const float x : { -corner.x, corner.x } )
	{
		for( const float z : { -corner.z, corner.z } )
		{
			const Vec3                       top( x, kTop, z );
			const std::vector<PhysicsActor*> links = AddChain( top, Vec3::V_Down, kLinks );
			AddBall( m_Crane, *links.front(), RigidTransform( top, Quat::V_Identity ) );

			const RigidTransform end( center + Vec3( x, corner.y, z ), Quat::V_Identity );
			m_Table->AddJoint( new_unique<BallJoint>( links.back(), 0, m_Table, 0, UnTransform( links.back()->GetPose(), end ) ) );
		}
	}
}

void JointScene::UpdateCrane()
{
	constexpr float kReach = 1.5f;

	const float x         = m_Crane->GetPose().position.x;
	float       direction = m_Crane->GetLinearVelocity().x < 0.0f ? -1.0f : 1.0f;
	if( x > kReach )
	{
		direction = -1.0f;
	}
	else if( x < -kReach )
	{
		direction = 1.0f;
	}
	m_Crane->SetLinearVelocity( Vec3( direction * m_CraneSpeed, 0.0f, 0.0f ) );
}

void JointScene::BuildStairs()
{
	constexpr int   kSteps  = 10;
	constexpr float kHeight = 0.2f;
	constexpr float kDepth  = 0.3f;
	constexpr float kWidth  = 3.0f;
	constexpr float kTopEnd = 2.0f;

	// Note: They go down to the front, each one a box down to the floor, and the last is a landing to stand on
	for( int i = 0; i < kSteps; ++i )
	{
		const float height = kHeight * static_cast<float>( i + 1 );
		const float depth  = i == kSteps - 1 ? kTopEnd : kDepth;
		const Vec3  center( 0.0f, kFloorHeight + height * 0.5f, kDepth * static_cast<float>( i ) + ( depth - kDepth ) * 0.5f );
		Keep( AddLabBox( Vec3( kWidth, height, depth ), RigidTransform( center, Quat::V_Identity ), BodyType::Static ) );
	}

	const Vec3 top( 0.0f, kFloorHeight + kHeight * static_cast<float>( kSteps ), kDepth * static_cast<float>( kSteps ) );
	AddRagdoll( RigidTransform( top, Quat::V_Identity ), Vec3( 0.0f, 0.0f, -1.5f ), Vec3::V_Zero );
}

void JointScene::AddRagdoll( const RigidTransform& place, const Vec3& velocity, const Vec3& turning )
{
	if( m_Ragdoll != nullptr )
	{
		Remove( *m_Ragdoll );
	}
	m_Ragdoll = &Keep( AddLabRagdoll( place ) );
	m_Ragdoll->GetActor()->SetVelocity( velocity, turning );
	UpdateRagdoll();
}

void JointScene::UpdateRagdoll()
{
	for( u32 i = 0; i < m_Ragdoll->GetActor()->GetJointCount(); ++i )
	{
		m_Ragdoll->GetActor()->GetJoint( i ).SetFriction( m_RagdollFriction );
	}
}

float JointScene::GetFastestPart() const
{
	float speed = 0.0f;
	for( u32 i = 0; i < m_Ragdoll->GetActor()->GetBodyCount(); ++i )
	{
		speed = Max( speed, m_Ragdoll->GetActor()->GetBodyLinearVelocity( i ).Length() );
	}
	return speed;
}

void JointScene::DropRagdoll()
{
	constexpr float kHeight = 3.0f;

	// Note: Turns that don't repeat
	++m_DropCount;
	const float count = static_cast<float>( m_DropCount );
	const Vec3  turn( count * 97.0f, count * 61.0f, count * 37.0f );
	const Vec3  turning = Vec3( sinf( count ), cosf( count ), sinf( count * 2.0f ) ) * Scalar( 4.0f );
	AddRagdoll( RigidTransform( Vec3( 0.0f, kHeight, 1.5f ), GetQuatFromEuler( turn ) ), Vec3::V_Zero, turning );
}

PhysicsActor& JointScene::AddMoving( Entity& entity, float mass )
{
	Keep( entity ).GetComponent<PhysicsComponent>()->SetMass( mass );
	return *entity.GetActor();
}

BallJoint& JointScene::AddBall( PhysicsActor* first, PhysicsActor& second, const RigidTransform& place )
{
	if( first != nullptr )
	{
		m_Balls.push_back( &first->AddChild( second, new_unique<BallJoint>( first, 0, &second, 0, UnTransform( first->GetPose(), place ) ) ) );
	}
	else
	{
		m_Balls.push_back( &second.AddJoint( new_unique<BallJoint>( nullptr, 0, &second, 0, UnTransform( second.GetPose(), place ) ) ) );
	}
	return *m_Balls.back();
}

float JointScene::GetMostStretched() const
{
	float stretch = 0.0f;
	for( const Joint* joint : GetWorld().GetJoints() )
	{
		// Note: A spring is meant to
		if( joint->GetType() == JointType::Spring )
			continue;

		stretch = Max( stretch, joint->GetStretch().Length() );
	}
	return stretch;
}

void JointScene::Update()
{
	if( !ImGui::GetIO().WantCaptureKeyboard && ImGui::IsKeyPressed( ImGuiKey_R, false ) )
	{
		Build();
	}
	if( m_Crane != nullptr )
	{
		UpdateCrane();
	}

	for( Entity* entity : m_Entities )
	{
		DrawLabEntity( *entity, IsWireframe() );
	}

	PhysicsDrawSettings settings;
	settings.bIslands = m_bShowIslands;
	settings.bJoints  = m_bDrawJoints;
	DrawPhysicsWorld( App::GetEditor()->GetDebugDraw(), GetWorld(), settings );
}

void JointScene::DrawWindow()
{
	static const char* const kSetupNames[]    = { "Pendulums", "Chain with a weight", "Falling chain", "Arm", "Door", "Ragdoll", "Springs", "Platform", "Table" };
	static const char* const kSetupComments[] = {
	    "Five balls let go from the same angle. The longer, the slower, and one four times as long takes twice the time.",
	    "The links weigh 1 kg. The heavier the weight is next to them, the more the joints stretch.",
	    "A chain standing on its end, pushed at its top. It falls and comes to rest on the floor, neither stretched nor inside it.",
	    "Held to the world at its shoulder. Its axis, in yellow, stays inside the cyan cone, and the twist around it between the two "
	    "pink lines. Click it to push it.",
	    "It turns around its hinges, between the two pink lines. Its motor opens or closes it when it has any torque. Click it to push it.",
	    "One entity with the 15 bodies and 14 joints of the labs' humanoid.collider: hinges at its knees and elbows, and balls at the others. "
	    "Click it to push it, or drop it in another pose.",
	    "Each weight at the back swings twice as fast as the one at its left. Those at the front swing once a second, with more damping to the right.",
	    "It hangs from four springs and a ball falls on it. Click it to push it.",
	    "The table is locked onto the last link of four chains, and has no parent. Each link is a child of the one above, and the first "
	    "ones are locked to the world, or children of the crane. Click it to push it.",
	};

	int setup = static_cast<int>( m_Setup );
	if( ImGui::Combo( "Setup", &setup, kSetupNames, static_cast<int>( Setup::Count ) ) )
	{
		m_Setup = static_cast<Setup>( setup );
		Build();
	}
	ImGui::TextWrapped( "%s", kSetupComments[static_cast<int>( m_Setup )] );

	bool bStartAgain = false;
	if( m_Setup == Setup::Chain || m_Setup == Setup::FallingChain )
	{
		ImGui::SliderInt( "Links", &m_LinkCount, 1, 30 );
		bStartAgain = ImGui::IsItemDeactivatedAfterEdit();
	}
	if( m_Setup == Setup::Chain )
	{
		ImGui::SliderFloat( "Weight", &m_Weight, 1.0f, 100.0f, "%.0f kg" );
		bStartAgain |= ImGui::IsItemDeactivatedAfterEdit();
	}
	if( m_Setup == Setup::Arm )
	{
		DrawArmSettings();
	}
	if( m_Setup == Setup::Door )
	{
		DrawDoorSettings();
	}
	if( m_Setup == Setup::Ragdoll )
	{
		DrawRagdollSettings();
	}
	if( m_Setup == Setup::Platform )
	{
		DrawPlatformSettings();
	}
	if( m_Setup == Setup::Table )
	{
		DrawTableSettings();
	}

	if( ImGui::Button( "Start again (R)" ) || bStartAgain )
	{
		Build();
	}
	ImGui::SliderFloat( "Push", &m_Push, 0.0f, 100.0f, "%.1f kg m/s" );
	DrawPauseSettings();
	ImGui::Checkbox( "Draw joints", &m_bDrawJoints );
	DrawSleepSettings( m_bShowIslands );
	ImGui::Text( "Most stretched joint %.2f mm", GetMostStretched() * 1000.0f );
	ImGui::Text( "Step %.3f ms", GetWorld().Editor_GetStepCost() );
}

void JointScene::DrawArmSettings()
{
	bool bChanged = ImGui::SliderFloat( "Cone", &m_Cone, 1.0f, 180.0f, "%.0f deg" );
	bChanged |= ImGui::SliderFloat( "Cone's lean", &m_ConeLean, -90.0f, 90.0f, "%.0f deg" );
	bChanged |= ImGui::SliderFloat( "Lowest twist", &m_LowestTwist, -180.0f, 0.0f, "%.0f deg" );
	bChanged |= ImGui::SliderFloat( "Highest twist", &m_HighestTwist, 0.0f, 180.0f, "%.0f deg" );
	bChanged |= ImGui::SliderFloat( "Friction", &m_Friction, 0.0f, 20.0f, "%.1f N m" );
	if( bChanged )
	{
		UpdateArm();
	}
	ImGui::Text( "Leans %.1f deg, twisted %.1f deg", ToDegrees( m_Balls.front()->GetLean() ), ToDegrees( m_Balls.front()->GetTwist() ) );
}

void JointScene::DrawDoorSettings()
{
	bool bChanged = ImGui::SliderFloat( "Lowest angle", &m_LowestAngle, -300.0f, 0.0f, "%.0f deg" );
	bChanged |= ImGui::SliderFloat( "Highest angle", &m_HighestAngle, 0.0f, 300.0f, "%.0f deg" );
	bChanged |= ImGui::SliderFloat( "Friction", &m_DoorFriction, 0.0f, 20.0f, "%.1f N m" );
	bChanged |= ImGui::SliderFloat( "Motor speed", &m_MotorSpeed, -180.0f, 180.0f, "%.0f deg/s" );
	bChanged |= ImGui::SliderFloat( "Motor torque", &m_MotorTorque, 0.0f, 50.0f, "%.1f N m" );
	if( bChanged )
	{
		UpdateDoor();
	}
	ImGui::Text( "Open %.1f deg", ToDegrees( m_Door->GetAngle() ) );
}

void JointScene::DrawPlatformSettings()
{
	bool bChanged = ImGui::SliderFloat( "Frequency", &m_Frequency, 0.5f, 10.0f, "%.1f swings/s" );
	bChanged |= ImGui::SliderFloat( "Damping", &m_Damping, 0.0f, 2.0f, "%.2f" );
	bChanged |= ImGui::SliderFloat( "Longest", &m_Longest, 1.0f, 3.0f, "%.2f m" );
	if( bChanged )
	{
		UpdatePlatform();
	}
}

void JointScene::DrawTableSettings()
{
	if( ImGui::Checkbox( "Hang from a crane", &m_bHasCrane ) )
	{
		Build();
	}
	ImGui::BeginDisabled( !m_bHasCrane );
	ImGui::SliderFloat( "Crane's speed", &m_CraneSpeed, 0.0f, 3.0f, "%.1f m/s" );
	ImGui::EndDisabled();

	ImGui::BeginDisabled( m_Table->GetJointCount() == 0 );
	if( ImGui::Button( "Let a chain go" ) )
	{
		m_Table->RemoveJoint( m_Table->GetJoint( m_Table->GetJointCount() - 1 ) );
	}
	ImGui::SetItemTooltip( "Takes out one of the joints that hold the table" );
	ImGui::EndDisabled();
}

void JointScene::DrawRagdollSettings()
{
	if( ImGui::SliderFloat( "Friction", &m_RagdollFriction, 0.0f, 20.0f, "%.1f N m" ) )
	{
		UpdateRagdoll();
	}
	ImGui::SliderFloat( "Throw speed", &m_Throw, 0.0f, 15.0f, "%.1f m/s" );
	if( ImGui::Button( "Throw" ) )
	{
		m_Ragdoll->GetActor()->SetVelocity( Normalize( Vec3( 0.0f, 1.0f, -1.0f ) ) * Scalar( m_Throw ), Vec3::V_Zero );
	}
	ImGui::SameLine();
	if( ImGui::Button( "Drop in another pose" ) )
	{
		DropRagdoll();
	}
	ImGui::Text( "Fastest part %.3f m/s", GetFastestPart() );
}
