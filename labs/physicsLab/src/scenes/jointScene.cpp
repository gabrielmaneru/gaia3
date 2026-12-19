#include "jointScene.h"

#include "labEntities.h"

#include <components/rigidBodyComponent.h>
#include <core/app.h>
#include <editor/editorShell.h>
#include <editor/physicsDraw.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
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
			const float length = 1.0f + static_cast<float>( i ) * 0.75f;
			const Vec3  top( 0.0f, kTop, ( static_cast<float>( i ) - 2.0f ) * 1.2f );
			const Quat  turn  = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 40.0f ) );
			const Vec3  place = top + turn.Rotate( Vec3( 0.0f, -length, 0.0f ) );
			RigidBody&  ball  = AddBody( AddLabSphere( kBallRadius, RigidTransform( place, turn ) ), 1.0f );
			AddBall( nullptr, &ball, RigidTransform( top, Quat::V_Identity ) );
		}
		break;
	case Setup::Chain: {
		RigidBody& last = AddChain( Vec3( 0.0f, kTop, 0.0f ), Vec3::V_Right );
		const Vec3 end  = last.GetPose().position + Vec3( 0.2f, 0.0f, 0.0f );
		RigidBody& ball = AddBody( AddLabSphere( kBallRadius, RigidTransform( end + Vec3( kBallRadius, 0.0f, 0.0f ), Quat::V_Identity ) ), m_Weight );
		AddBall( &last, &ball, RigidTransform( end, Quat::V_Identity ) );
		break;
	}
	case Setup::FallingChain:
		// Note: With a push at its top, or it would stay standing
		AddChain( Vec3( 0.0f, kFloorHeight + 0.5f, 0.0f ), Vec3::V_Up ).SetLinearVelocity( Vec3( 1.0f, 0.0f, 0.5f ) );
		GetWorld().RemoveJoint( m_Balls.front().get() );
		m_Balls.erase( m_Balls.begin() );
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
	case Setup::Count:
		break;
	}
}

void JointScene::Clear()
{
	// Note: The joints leave the world with their bodies
	EntityScene::Clear();
	m_Ragdoll = nullptr;
	m_Balls.clear();
	m_Springs.clear();
	m_Door.reset();
}

RigidBody& JointScene::AddChain( const Vec3& start, const Vec3& direction )
{
	constexpr float kLinkLength = 0.4f;
	constexpr float kRadius     = kLinkLength * 0.25f;
	constexpr float kLinkMass   = 1.0f;

	// Note: Its links are along Y, like a capsule
	const Quat turn  = GetQuatFromRotationVector( Cross( Vec3::V_Up, direction ) * Scalar( kPi * 0.5f ) );
	RigidBody* last  = nullptr;
	Vec3       place = start;
	for( int i = 0; i < m_LinkCount; ++i )
	{
		RigidBody& link = AddBody( AddLabCapsule( kRadius, RigidTransform( place + direction * Scalar( kLinkLength * 0.5f ), turn ) ), kLinkMass );
		AddBall( last, &link, RigidTransform( place, turn ) );
		last = &link;
		place += direction * Scalar( kLinkLength );
	}
	return *last;
}

void JointScene::BuildArm()
{
	constexpr float kMass = 2.0f;

	const Vec3 shoulder( 0.0f, kTop, 0.0f );
	RigidBody& arm = AddBody( AddLabBox( Vec3( 0.5f, 2.0f, 0.2f ), RigidTransform( shoulder - Vec3( 0.0f, 1.0f, 0.0f ), Quat::V_Identity ) ), kMass );
	AddBall( nullptr, &arm, RigidTransform( shoulder, Quat::V_Identity ) );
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
	const Vec3 side( -halfSize.x, kFloorHeight + halfSize.y + 0.1f, 0.0f );
	RigidBody& door = AddBody( AddLabBox( halfSize * Scalar( 2.0f ), RigidTransform( side + Vec3( halfSize.x, 0.0f, 0.0f ), Quat::V_Identity ) ), kMass );
	m_Door          = new_unique<HingeJoint>( nullptr, &door, RigidTransform( side, GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) );
	GetWorld().AddJoint( m_Door.get() );
	UpdateDoor();
}

void JointScene::UpdateDoor()
{
	m_Door->SetRange( ToRadians( m_LowestAngle ), ToRadians( m_HighestAngle ) );
	m_Door->SetFriction( m_DoorFriction );
	m_Door->SetMotor( ToRadians( m_MotorSpeed ), m_MotorTorque );
}

SpringJoint& JointScene::AddSpring( RigidBody* body, const Vec3& onWorld, const Vec3& onBody )
{
	SpringJoint& spring = *m_Springs.emplace_back( new_unique<SpringJoint>( nullptr, body, onWorld, onBody ) );
	GetWorld().AddJoint( &spring );
	return spring;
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
			const Vec3 top( x, kTop, bDamped ? kSpacing : -kSpacing );
			const Vec3 bottom = top - Vec3( 0.0f, kLength, 0.0f );
			RigidBody& weight = AddBody( AddLabBox( Vec3::V_One * Scalar( kSize ), RigidTransform( bottom - Vec3( 0.0f, kSize * 0.5f, 0.0f ), Quat::V_Identity ) ), 1.0f );
			AddSpring( &weight, top, bottom ).SetSpring( bDamped ? 1.0f : frequencies[i], bDamped ? dampings[i] : 0.0f );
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
	RigidBody& platform = AddBody( AddLabBox( halfSize * Scalar( 2.0f ), RigidTransform( center, Quat::V_Identity ) ), kMass );
	for( const float x : { -halfSize.x, halfSize.x } )
	{
		for( const float z : { -halfSize.z, halfSize.z } )
		{
			AddSpring( &platform, center + Vec3( x * 1.3f, halfSize.y + kLength, z * 1.3f ), center + Vec3( x * 0.9f, halfSize.y, z * 0.9f ) );
		}
	}
	UpdatePlatform();
	AddBody( AddLabSphere( 0.3f, RigidTransform( center + Vec3( 0.8f, 2.0f, 0.3f ), Quat::V_Identity ) ), kMass * 0.1f );
}

void JointScene::UpdatePlatform()
{
	for( const unique<SpringJoint>& spring : m_Springs )
	{
		spring->SetSpring( m_Frequency, m_Damping );
		spring->SetRange( 0.0f, m_Longest );
	}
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
		Remove( *m_Ragdoll->GetOwner() );
	}
	m_Ragdoll = Keep( AddLabRagdoll( place ) ).GetComponent<RigidBodyComponent>();
	m_Ragdoll->SetVelocity( velocity, turning );
	UpdateRagdoll();
}

void JointScene::UpdateRagdoll()
{
	for( u32 i = 0; i < m_Ragdoll->GetJointCount(); ++i )
	{
		m_Ragdoll->GetJoint( i ).SetFriction( m_RagdollFriction );
	}
}

float JointScene::GetFastestPart() const
{
	float speed = 0.0f;
	for( u32 i = 0; i < m_Ragdoll->GetBodyCount(); ++i )
	{
		speed = Max( speed, m_Ragdoll->GetBody( i ).GetLinearVelocity().Length() );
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

RigidBody& JointScene::AddBody( Entity& entity, float mass )
{
	RigidBodyComponent* body = Keep( entity ).GetComponent<RigidBodyComponent>();
	body->SetMass( mass );
	return body->GetBody();
}

BallJoint& JointScene::AddBall( RigidBody* first, RigidBody* second, const RigidTransform& place )
{
	BallJoint& joint = *m_Balls.emplace_back( new_unique<BallJoint>( first, second, place ) );
	GetWorld().AddJoint( &joint );
	return joint;
}

float JointScene::GetMostStretched() const
{
	float stretch = 0.0f;
	for( const Joint* joint : GetWorld().GetJoints() )
	{
		// Note: A spring is meant to
		if( dynamic_cast<const SpringJoint*>( joint ) != nullptr )
			continue;

		stretch = Max( stretch, ( joint->GetSecondPlace().position - joint->GetFirstPlace().position ).Length() );
	}
	return stretch;
}

void JointScene::Update()
{
	if( !ImGui::GetIO().WantCaptureKeyboard && ImGui::IsKeyPressed( ImGuiKey_R, false ) )
	{
		Build();
	}

	for( Entity* entity : m_Entities )
	{
		DrawLabEntity( *entity, GetView() );
	}

	PhysicsDrawSettings settings;
	settings.bIslands = m_bShowIslands;
	settings.bJoints  = m_bDrawJoints;
	DrawPhysicsWorld( App::GetEditor()->GetDebugDraw(), GetWorld(), settings );
}

void JointScene::DrawWindow()
{
	static const char* const kSetupNames[]    = { "Pendulums", "Chain with a weight", "Falling chain", "Arm", "Door", "Ragdoll", "Springs", "Platform" };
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

	if( ImGui::Button( "Start again (R)" ) || bStartAgain )
	{
		Build();
	}
	ImGui::SliderFloat( "Push", &m_Push, 0.0f, 100.0f, "%.1f kg m/s" );
	DrawPauseSettings();
	ImGui::Checkbox( "Draw joints", &m_bDrawJoints );
	DrawSleepSettings( m_bShowIslands );
	ImGui::Text( "Most stretched joint %.2f mm", GetMostStretched() * 1000.0f );
	ImGui::Text( "Step %.3f ms", GetWorld().GetStepCost() );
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

void JointScene::DrawRagdollSettings()
{
	if( ImGui::SliderFloat( "Friction", &m_RagdollFriction, 0.0f, 20.0f, "%.1f N m" ) )
	{
		UpdateRagdoll();
	}
	ImGui::SliderFloat( "Throw speed", &m_Throw, 0.0f, 15.0f, "%.1f m/s" );
	if( ImGui::Button( "Throw" ) )
	{
		m_Ragdoll->SetVelocity( Normalize( Vec3( 0.0f, 1.0f, -1.0f ) ) * Scalar( m_Throw ), Vec3::V_Zero );
	}
	ImGui::SameLine();
	if( ImGui::Button( "Drop in another pose" ) )
	{
		DropRagdoll();
	}
	ImGui::Text( "Fastest part %.3f m/s", GetFastestPart() );
}
