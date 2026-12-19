#include "jointScene.h"

#include <core/app.h>
#include <editor/editorShell.h>
#include <editor/physicsDraw.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/sphereCollider.h>

#include <imgui.h>

#include <chrono>
#include <math.h>
#include <utility>

namespace
{
constexpr float kFloorHeight = -3.0f;
constexpr float kTop         = 2.0f;
} // namespace

JointScene::JointScene()
{
	Build();
}

JointScene::~JointScene()
{
	Clear();
}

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
	AddObject( new_unique<BoxCollider>( Vec3( 10.0f, 0.5f, 10.0f ) ), RigidTransform( Vec3( 0.0f, kFloorHeight - 0.5f, 0.0f ), Quat::V_Identity ), 1.0f, BodyType::Static );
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
			RigidBody&  ball  = AddObject( new_unique<SphereCollider>( kBallRadius ), RigidTransform( place, turn ), 1.0f );
			AddBall( nullptr, &ball, RigidTransform( top, Quat::V_Identity ) );
		}
		break;
	case Setup::Chain: {
		RigidBody& last = AddChain( Vec3( 0.0f, kTop, 0.0f ), Vec3::V_Right );
		const Vec3 end  = last.GetPose().position + Vec3( 0.2f, 0.0f, 0.0f );
		RigidBody& ball = AddObject( new_unique<SphereCollider>( kBallRadius ), RigidTransform( end + Vec3( kBallRadius, 0.0f, 0.0f ), Quat::V_Identity ), m_Weight );
		AddBall( &last, &ball, RigidTransform( end, Quat::V_Identity ) );
		break;
	}
	case Setup::FallingChain:
		// Note: With a push at its top, or it would stay standing
		AddChain( Vec3( 0.0f, kFloorHeight + 0.5f, 0.0f ), Vec3::V_Up ).SetLinearVelocity( Vec3( 1.0f, 0.0f, 0.5f ) );
		m_World.RemoveJoint( m_Balls.front().get() );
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
	for( const unique<Object>& object : m_Objects )
	{
		m_World.RemoveCollider( object->collider.get() );
		m_World.RemoveBody( &object->body );
	}
	m_Balls.clear();
	m_Springs.clear();
	m_Door.reset();
	m_Ragdoll.reset();
	m_Objects.clear();
	m_World.Reset();
}

RigidBody& JointScene::AddChain( const Vec3& start, const Vec3& direction )
{
	constexpr float kLinkLength = 0.4f;
	constexpr float kRadius     = 0.08f;
	constexpr float kLinkMass   = 1.0f;

	// Note: Its links are along Y, like a capsule
	const Quat turn  = GetQuatFromRotationVector( Cross( Vec3::V_Up, direction ) * Scalar( kPi * 0.5f ) );
	RigidBody* last  = nullptr;
	Vec3       place = start;
	for( int i = 0; i < m_LinkCount; ++i )
	{
		RigidBody& link = AddObject( new_unique<CapsuleCollider>( kRadius, kLinkLength * 0.5f - kRadius ), RigidTransform( place + direction * Scalar( kLinkLength * 0.5f ), turn ), kLinkMass );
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
	RigidBody& arm = AddObject( new_unique<BoxCollider>( Vec3( 0.25f, 1.0f, 0.1f ) ), RigidTransform( shoulder - Vec3( 0.0f, 1.0f, 0.0f ), Quat::V_Identity ), kMass );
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
	RigidBody& door = AddObject( new_unique<BoxCollider>( halfSize ), RigidTransform( side + Vec3( halfSize.x, 0.0f, 0.0f ), Quat::V_Identity ), kMass );
	m_Door          = new_unique<HingeJoint>( nullptr, &door, RigidTransform( side, GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) );
	m_World.AddJoint( m_Door.get() );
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
	m_World.AddJoint( &spring );
	return spring;
}

void JointScene::BuildSprings()
{
	constexpr int   kCount    = 4;
	constexpr float kHalfSize = 0.2f;
	constexpr float kLength   = 1.5f;
	constexpr float kSpacing  = 1.2f;

	const float frequencies[kCount] = { 0.5f, 1.0f, 2.0f, 4.0f };
	const float dampings[kCount]    = { 0.0f, 0.1f, 0.3f, 1.0f };
	for( int i = 0; i < kCount; ++i )
	{
		const float x = ( static_cast<float>( i ) - 1.5f ) * kSpacing;
		for( const bool bDamped : { false, true } )
		{
			const Vec3 top( x, kTop, bDamped ? kSpacing : -kSpacing );
			const Vec3 bottom = top - Vec3( 0.0f, kLength, 0.0f );
			RigidBody& weight = AddObject( new_unique<BoxCollider>( Vec3( kHalfSize, kHalfSize, kHalfSize ) ), RigidTransform( bottom - Vec3( 0.0f, kHalfSize, 0.0f ), Quat::V_Identity ), 1.0f );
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
	RigidBody& platform = AddObject( new_unique<BoxCollider>( halfSize ), RigidTransform( center, Quat::V_Identity ), kMass );
	for( const float x : { -halfSize.x, halfSize.x } )
	{
		for( const float z : { -halfSize.z, halfSize.z } )
		{
			AddSpring( &platform, center + Vec3( x * 1.3f, halfSize.y + kLength, z * 1.3f ), center + Vec3( x * 0.9f, halfSize.y, z * 0.9f ) );
		}
	}
	UpdatePlatform();
	AddObject( new_unique<SphereCollider>( 0.3f ), RigidTransform( center + Vec3( 0.8f, 2.0f, 0.3f ), Quat::V_Identity ), kMass * 0.1f );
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
	constexpr float kWidth  = 1.5f;
	constexpr float kTopEnd = 1.0f;

	// Note: They go down to the front, each one a box down to the floor, and the last is a landing to stand on
	for( int i = 0; i < kSteps; ++i )
	{
		const float halfHeight = kHeight * 0.5f * static_cast<float>( i + 1 );
		const float halfDepth  = i == kSteps - 1 ? kTopEnd : kDepth * 0.5f;
		const Vec3  center( 0.0f, kFloorHeight + halfHeight, kDepth * static_cast<float>( i ) - kDepth * 0.5f + halfDepth );
		AddObject( new_unique<BoxCollider>( Vec3( kWidth, halfHeight, halfDepth ) ), RigidTransform( center, Quat::V_Identity ), 1.0f, BodyType::Static );
	}

	const Vec3 top( 0.0f, kFloorHeight + kHeight * static_cast<float>( kSteps ), kDepth * static_cast<float>( kSteps ) );
	m_Ragdoll = new_unique<LabRagdoll>( m_World, RigidTransform( top, Quat::V_Identity ) );
	m_Ragdoll->SetFriction( m_RagdollFriction );
	m_Ragdoll->SetVelocity( Vec3( 0.0f, 0.0f, -1.5f ), Vec3::V_Zero );
}

void JointScene::DropRagdoll()
{
	constexpr float kHeight = 3.0f;

	// Note: Turns that don't repeat
	++m_DropCount;
	const float count = static_cast<float>( m_DropCount );
	const Vec3  turn( count * 97.0f, count * 61.0f, count * 37.0f );
	m_Ragdoll.reset();
	m_Ragdoll = new_unique<LabRagdoll>( m_World, RigidTransform( Vec3( 0.0f, kHeight, 1.5f ), GetQuatFromEuler( turn ) ) );
	m_Ragdoll->SetFriction( m_RagdollFriction );
	m_Ragdoll->SetVelocity( Vec3::V_Zero, Vec3( sinf( count ), cosf( count ), sinf( count * 2.0f ) ) * Scalar( 4.0f ) );
}

RigidBody& JointScene::AddObject( unique<Collider> collider, const RigidTransform& pose, float mass, BodyType type )
{
	Object& object  = *m_Objects.emplace_back( new_unique<Object>() );
	object.collider = std::move( collider );
	object.collider->SetBody( &object.body );
	object.body.SetType( type );
	object.body.SetMassProperties( mass, object.collider->GetMassProperties() );
	object.body.Place( pose );
	m_World.AddBody( &object.body );
	m_World.AddCollider( object.collider.get() );
	return object.body;
}

BallJoint& JointScene::AddBall( RigidBody* first, RigidBody* second, const RigidTransform& place )
{
	BallJoint& joint = *m_Balls.emplace_back( new_unique<BallJoint>( first, second, place ) );
	m_World.AddJoint( &joint );
	return joint;
}

float JointScene::GetMostStretched() const
{
	float stretch = 0.0f;
	for( const Joint* joint : m_World.GetJoints() )
	{
		// Note: A spring is meant to
		if( dynamic_cast<const SpringJoint*>( joint ) != nullptr )
			continue;

		stretch = Max( stretch, ( joint->GetSecondPlace().position - joint->GetFirstPlace().position ).Length() );
	}
	return stretch;
}

void JointScene::OnClicked( const Ray& ray )
{
	constexpr float kReach = 1000.0f;

	QueryHit hit;
	if( m_World.Raycast( ray, kReach, hit ) )
	{
		hit.collider->GetBody()->ApplyImpulseAt( ray.direction * Scalar( m_Push ), hit.point );
	}
}

void JointScene::Update()
{
	if( !ImGui::GetIO().WantCaptureKeyboard && ImGui::IsKeyPressed( ImGuiKey_R, false ) )
	{
		Build();
	}

	if( !m_bPaused )
	{
		const auto start = std::chrono::steady_clock::now();
		m_World.Update( m_World.GetStepTime() );
		m_StepTime = std::chrono::duration<float, std::milli>( std::chrono::steady_clock::now() - start ).count();
	}

	if( m_Ragdoll != nullptr && m_bDrawModel )
	{
		const Color kColor( 0.35f, 0.45f, 0.6f );
		m_Ragdoll->DrawModel( kColor );
	}

	PhysicsDrawSettings settings;
	settings.bColliders = true;
	settings.bJoints    = m_bDrawJoints;
	DrawPhysicsWorld( App::GetEditor()->GetDebugDraw(), m_World, settings );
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
	    "15 bodies and 14 joints from the labs' humanoid.collider: hinges at its knees and elbows, and balls at the others. "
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
	ImGui::Checkbox( "Paused", &m_bPaused );
	ImGui::SameLine();
	ImGui::Checkbox( "Draw joints", &m_bDrawJoints );
	ImGui::Text( "Most stretched joint %.2f mm", GetMostStretched() * 1000.0f );
	ImGui::Text( "Step %.3f ms", m_StepTime );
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
		m_Ragdoll->SetFriction( m_RagdollFriction );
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
	ImGui::Checkbox( "Draw model", &m_bDrawModel );
	ImGui::Text( "Fastest part %.3f m/s", m_Ragdoll->GetFastest() );
}
