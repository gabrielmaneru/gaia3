#include "jointScene.h"

#include "labEntities.h"

#include <app/components/physicsComponent.h>
#include <app/scene/entity.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/physicsWorld.h>

#include <imgui.h>

#include <iterator>
#include <math.h>

namespace
{
constexpr float kFloorHeight = -3.0f;
constexpr float kTop         = 2.0f;

// Note: Of the balls of the pendulums and the chain
constexpr float kBallRadius = 0.3f;

// Note: The ball joints of the engine's humanoid, by their order in its collider. The others are the hinges of its knees and elbows
struct Limb
{
	const char* name;
	u32         joint;
};
constexpr Limb kLimbs[] = { { "Right shoulder", 8 }, { "Right hip", 11 }, { "Right wrist", 10 }, { "Right ankle", 13 }, { "Left shoulder", 2 }, { "Left hip", 5 }, { "Left wrist", 4 }, { "Left ankle", 7 }, { "Spine", 0 }, { "Neck", 1 } };
} // namespace

JointScene::JointScene()
{
	AddSetup( "Pendulums", "The longer the pendulum, the slower it swings." );
	SetHelp( "Five balls let go from the same angle. One four times as long takes twice the time." );
	AddSetup( "Chain with a weight", "The heavier the weight, the more the joints stretch." );
	SetHelp( "The links weigh 1 kg each." );
	LabSetup& falling     = AddSetup( "Falling chain", "It falls and comes to rest on the floor." );
	falling.view.target   = Vec3( 0.0f, -1.8f, 0.0f );
	falling.view.distance = 8.0f;
	SetHelp( "A chain that stands on its end, pushed at its top. It ends neither stretched nor inside the floor." );
	LabSetup& door     = AddSetup( "Door", "Its motor opens and closes it, and pushes away what is in its way." );
	door.view.target   = Vec3( 0.0f, -2.0f, 0.0f );
	door.view.distance = 6.0f;
	door.view.yaw      = 160.0f;
	SetHelp( "A hinge that only turns between the two pink lines. Click the door to push it." );

	LabSetup& springs     = AddSetup( "Springs", "Each weight at the back swings twice as fast as the one at its left." );
	springs.view.distance = 9.0f;
	SetHelp( "Those at the front swing once a second, with more damping to the right." );
	LabSetup& platform     = AddSetup( "Platform", "It hangs from four springs, and a ball falls on another side every two seconds." );
	platform.view.target   = Vec3( 0.0f, -1.0f, 0.0f );
	platform.view.distance = 8.0f;
	SetHelp( "Click it to push it." );
	AddSetup( "Table", "It is wider than the crane, so its four chains lean, and it tilts and turns as it swings." );
	SetHelp( "The table is locked onto the last link of each one, and has no parent. Each link is a child of the one above, and the "
	         "first ones are locked to the world, or are children of the crane. Click it to push it." );
	// Note: Looks at the stairs from their lower end
	LabSetup& ragdoll     = AddSetup( "Ragdoll", "One entity with 15 bodies and 14 joints." );
	ragdoll.view.target   = Vec3( 0.0f, -1.5f, 1.0f );
	ragdoll.view.distance = 8.0f;
	ragdoll.view.yaw      = 150.0f;
	SetHelp( "They come from the engine's humanoid.collider: hinges at its knees and elbows, and ball joints at the others. Click it to "
	         "push it, or drop it in another pose." );

	LabSetup& hanging     = AddSetup( "Hanging ragdoll", "The crane swings it until its shoulders and hips reach their limits." );
	hanging.view.target   = Vec3( 0.0f, -0.6f, 0.0f );
	hanging.view.distance = 5.5f;
	SetHelp( "It hangs by its right hand. Details shows the limits of one of its joints: its axis, in yellow, stays inside the cyan "
	         "cone, and the twist around it between the two pink lines. Click it to push it." );

	LabSetup& crowd   = AddSetup( "Crowd asleep", "Bodies at rest fall asleep, darker, and then cost nearly nothing." );
	crowd.view.target = Vec3( 0.0f, -2.0f, 0.0f );
	SetHelp( "Click one or throw a ball, and only the ones it hits wake up." );
}

void JointScene::Open()
{
	// Note: Off with ragdolls, as the lines would cover them
	m_bDrawJoints = GetOpenSetup() < Setup::Ragdoll;

	// Note: At the ragdoll's speed, the crane would move in time with the table and swing it higher and higher
	m_CraneSpeed = GetOpenSetup() == Setup::Table ? 1.0f : 1.5f;
	EntityScene::Open();
}

void JointScene::Build()
{
	Clear();
	Keep( AddLabBox( Vec3( 20.0f, 1.0f, 20.0f ), RigidTransform( Vec3( 0.0f, kFloorHeight - 0.5f, 0.0f ), Quat::V_Identity ), BodyType::Static ) );
	switch( GetOpenSetup() )
	{
	case Setup::Pendulum:
		// Note: The chains have different lengths and start at the same angle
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
	case Setup::Chain:
		BuildChain();
		break;

	case Setup::FallingChain:
		// Note: Starts with a push at its top, or it would stay standing
		AddChain( Vec3( 0.0f, kFloorHeight + 0.5f, 0.0f ), Vec3::V_Up, m_LinkCount ).back()->SetLinearVelocity( Vec3( 1.0f, 0.0f, 0.5f ) );
		break;
	case Setup::Door:
		BuildDoor();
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
	case Setup::Ragdoll:
		BuildStairs();
		break;
	case Setup::Hanging:
		BuildHanging();
		break;
	case Setup::Crowd:
		BuildCrowd();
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
	m_LooseBalls.clear();
	m_Door           = nullptr;
	m_Table          = nullptr;
	m_Crane          = nullptr;
	m_CraneDirection = 1.0f;
}

std::vector<PhysicsActor*> JointScene::AddChain( const Vec3& start, const Vec3& direction, int linkCount )
{
	constexpr float kLinkLength = 0.4f;
	constexpr float kRadius     = kLinkLength * 0.25f;
	constexpr float kLinkMass   = 1.0f;

	// Note: The links are along Y, like a capsule
	const Vec3                 axis = NormalizeSafe( Cross( Vec3::V_Up, direction ), Vec3::V_Right );
	const Quat                 turn = GetQuatFromRotationVector( axis * Scalar( acosf( Clamp( Vec3::V_Up.Dot( direction ), -1.0f, 1.0f ) ) ) );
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

void JointScene::BuildChain()
{
	const Vec3                       top( 0.0f, kTop, 0.0f );
	const std::vector<PhysicsActor*> links = AddChain( top, Vec3::V_Right, m_LinkCount );
	AddBall( nullptr, *links.front(), RigidTransform( top, links.front()->GetPose().rotation ) );

	const Vec3    end  = links.back()->GetPose().position + Vec3( 0.2f, 0.0f, 0.0f );
	PhysicsActor& ball = AddMoving( AddLabSphere( kBallRadius, RigidTransform( end + Vec3( kBallRadius, 0.0f, 0.0f ), Quat::V_Identity ) ), m_Weight );
	AddBall( links.back(), ball, RigidTransform( end, Quat::V_Identity ) );
}

void JointScene::BuildHanging()
{
	constexpr u32   kHand  = 11;
	constexpr float kSpace = 0.06f;

	// Note: Where the tip of its right hand is, from the point between its feet
	const Vec3 hand( 0.205f, 0.69f, 0.0f );

	// Note: It starts lying on its left side, so all of it is under the crane
	const Vec3 place( 0.0f, 1.0f, 0.0f );
	const Quat turn = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) );
	AddCrane( place + Vec3( 0.0f, kSpace, 0.0f ), Vec3( 0.4f, 0.2f, 0.4f ) );
	AddRagdoll( RigidTransform( place - turn.Rotate( hand ), turn ), Vec3::V_Zero, Vec3::V_Zero );

	PhysicsActor& ragdoll = *m_Ragdoll->GetActor();
	ragdoll.AddJoint( new_unique<BallJoint>( m_Crane, 0, &ragdoll, kHand, UnTransform( m_Crane->GetPose(), RigidTransform( place, Quat::V_Identity ) ) ) );
	SelectLimb( m_Limb );
}

void JointScene::SelectLimb( int limb )
{
	m_Limb                 = limb;
	const BallJoint& joint = static_cast<const BallJoint&>( m_Ragdoll->GetActor()->GetJoint( kLimbs[limb].joint ) );
	m_LimbMiddle           = joint.GetFirstFrame().rotation;
	m_Cone                 = ToDegrees( joint.GetCone() );
	m_ConeLean             = 0.0f;
	m_LowestTwist          = ToDegrees( joint.GetLowestTwist() );
	m_HighestTwist         = ToDegrees( joint.GetHighestTwist() );
	m_Friction             = joint.GetFriction();
}

void JointScene::ApplyLimb()
{
	BallJoint&     joint = static_cast<BallJoint&>( m_Ragdoll->GetActor()->GetJoint( kLimbs[m_Limb].joint ) );
	RigidTransform frame = joint.GetFirstFrame();
	frame.rotation       = m_LimbMiddle * GetQuatFromEuler( Vec3( 0.0f, 0.0f, m_ConeLean ) );
	joint.SetFirstFrame( frame );
	joint.SetCone( ToRadians( m_Cone ) );
	joint.SetTwist( ToRadians( m_LowestTwist ), ToRadians( m_HighestTwist ) );
	joint.SetFriction( m_Friction );
}

void JointScene::BuildDoor()
{
	constexpr float kMass = 20.0f;
	const Vec3      halfSize( 0.5f, 1.0f, 0.03f );

	// Note: The door stands over the floor, with the hinges on its left
	const Vec3    side( -halfSize.x, kFloorHeight + halfSize.y + 0.1f, 0.0f );
	PhysicsActor& door = AddMoving( AddLabBox( halfSize * Scalar( 2.0f ), RigidTransform( side + Vec3( halfSize.x, 0.0f, 0.0f ), Quat::V_Identity ) ), kMass );
	m_Door             = &door.AddJoint( new_unique<HingeJoint>( nullptr, 0, &door, 0, RigidTransform( Vec3( -halfSize.x, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) ) );
	m_bOpening         = true;
	UpdateDoor();

	constexpr int   kBalls    = 4;
	constexpr float kRadius   = 0.2f;
	constexpr float kBallMass = 2.0f;
	for( int i = 0; i < kBalls; ++i )
	{
		m_LooseBalls.push_back( &AddMoving( AddLabSphere( kRadius, RigidTransform() ), kBallMass ) );
	}
	PlaceBalls();
}

void JointScene::UpdateDoor()
{
	m_Door->SetRange( ToRadians( m_LowestAngle ), ToRadians( m_HighestAngle ) );
	m_Door->SetFriction( m_DoorFriction );
	m_Door->SetMotor( ToRadians( m_bOpening ? m_MotorSpeed : -m_MotorSpeed ), m_MotorTorque );
}

void JointScene::MoveDoor()
{
	constexpr float kNearEnd = 2.0f;

	const float angle = ToDegrees( m_Door->GetAngle() );
	if( m_bOpening && angle > m_HighestAngle - kNearEnd )
	{
		m_bOpening = false;
		UpdateDoor();
	}
	else if( !m_bOpening && angle < m_LowestAngle + kNearEnd )
	{
		m_bOpening = true;
		UpdateDoor();
		PlaceBalls();
	}
}

void JointScene::PlaceBalls()
{
	constexpr float kHeight = 0.6f;

	// Note: Around the hinge, where the door is going to pass
	const Vec3 hinge( -0.5f, kFloorHeight + kHeight, 0.0f );
	for( u64 i = 0; i < m_LooseBalls.size(); ++i )
	{
		const float angle    = 25.0f + 20.0f * static_cast<float>( i );
		const float distance = i % 2 == 0 ? 0.8f : 0.55f;
		const Vec3  place    = hinge + GetQuatFromEuler( Vec3( 0.0f, angle, 0.0f ) ).Rotate( Vec3::V_Right ) * Scalar( distance );
		m_LooseBalls[i]->SetInterpolatedPose( RigidTransform( place, Quat::V_Identity ) );
		m_LooseBalls[i]->SetVelocity( Vec3::V_Zero, Vec3::V_Zero );
	}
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
	constexpr float kHeight = 1.6f;
	const Vec3      halfSize( 1.5f, 0.1f, 1.0f );
	const Vec3      center( 0.0f, kFloorHeight + kHeight, 0.0f );

	// Note: Only standing on the springs the platform would tip over, as a spring only pushes along its own line
	PhysicsActor& platform = AddMoving( AddLabBox( halfSize * Scalar( 2.0f ), RigidTransform( center, Quat::V_Identity ) ), kMass );
	for( const float x : { -halfSize.x, halfSize.x } )
	{
		for( const float z : { -halfSize.z, halfSize.z } )
		{
			AddSpring( platform, center + Vec3( x * 1.3f, halfSize.y + kLength, z * 1.3f ), center + Vec3( x * 0.9f, halfSize.y, z * 0.9f ) );
		}
	}
	UpdatePlatform();
	m_LooseBalls.push_back( &AddMoving( AddLabSphere( 0.3f, RigidTransform() ), kMass * 0.15f ) );
	m_DropCount = 0;
	DropBall();
}

void JointScene::DropBall()
{
	// Note: One corner after the other, so it leans to a different side each time
	const Vec3 kPlaces[] = { Vec3( 1.0f, 0.5f, 0.6f ), Vec3( -1.0f, 0.5f, -0.6f ), Vec3( 1.0f, 0.5f, -0.6f ), Vec3( -1.0f, 0.5f, 0.6f ) };

	m_LooseBalls[0]->SetInterpolatedPose( RigidTransform( kPlaces[m_DropCount % 4], Quat::V_Identity ) );
	m_LooseBalls[0]->SetVelocity( Vec3::V_Zero, Vec3::V_Zero );
	++m_DropCount;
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
	constexpr int   kLinks  = 8;
	constexpr float kLength = 3.2f;
	constexpr float kHeight = 2.8f;

	// Note: From the center of the table to its top, over a leg. The chains start nearer to each other than they end
	constexpr float kSize = 2.0f;
	const Vec3      onCrane( 0.35f, 0.0f, 0.25f );
	const Vec3      corner = Vec3( 0.35f, 0.3f, 0.25f ) * Scalar( kSize );
	const float     aside  = Vec3( corner.x - onCrane.x, 0.0f, corner.z - onCrane.z ).Length();
	const Vec3      center( 0.0f, kHeight - sqrtf( kLength * kLength - aside * aside ) - corner.y, 0.0f );

	if( m_bHasCrane )
	{
		AddCrane( Vec3( 0.0f, kHeight, 0.0f ), Vec3( 1.0f, 0.2f, 0.8f ) );
	}
	Entity& table = AddLabCompound( "table", RigidTransform( center, Quat::V_Identity ) );
	table.SetScale( Vec3::V_One * Scalar( kSize ) );
	m_Table = &AddMoving( table, kMass );
	for( const float x : { -1.0f, 1.0f } )
	{
		for( const float z : { -1.0f, 1.0f } )
		{
			const Vec3                       top( onCrane.x * x, kHeight, onCrane.z * z );
			const Vec3                       bottom = center + Vec3( corner.x * x, corner.y, corner.z * z );
			const std::vector<PhysicsActor*> links  = AddChain( top, Normalize( bottom - top ), kLinks );
			AddBall( m_Crane, *links.front(), RigidTransform( top, Quat::V_Identity ) );

			const RigidTransform end( bottom, Quat::V_Identity );
			m_Table->AddJoint( new_unique<BallJoint>( links.back(), 0, m_Table, 0, UnTransform( links.back()->GetPose(), end ) ) );
		}
	}

	// Note: Starts with a small spin, as the crane alone only tilts it
	m_Table->SetAngularVelocity( Vec3( 0.0f, 1.0f, 0.0f ) );
}

void JointScene::AddCrane( const Vec3& bottom, const Vec3& size )
{
	m_Crane = Keep( AddLabBox( size, RigidTransform( bottom + Vec3( 0.0f, size.y * 0.5f, 0.0f ), Quat::V_Identity ), BodyType::Kinematic ) ).GetActor();
}

void JointScene::UpdateCrane()
{
	constexpr float kReach        = 1.2f;
	constexpr float kAcceleration = 4.0f;

	// Note: Slows down before it turns around, as turning at once would pull too hard on what hangs from it
	const float x = m_Crane->GetPose().position.x;
	if( fabsf( x ) > kReach )
	{
		m_CraneDirection = x > 0.0f ? -1.0f : 1.0f;
	}
	const float speed  = m_Crane->GetLinearVelocity().x;
	const float change = kAcceleration * GetFrameTime();
	m_Crane->SetLinearVelocity( Vec3( speed + Clamp( m_CraneDirection * m_CraneSpeed - speed, -change, change ), 0.0f, 0.0f ) );
}

void JointScene::BuildStairs()
{
	constexpr int   kSteps  = 10;
	constexpr float kHeight = 0.2f;
	constexpr float kDepth  = 0.3f;
	constexpr float kWidth  = 3.0f;
	constexpr float kTopEnd = 2.0f;

	// Note: The stairs go down to the front. Each step is a box down to the floor, and the last one is a landing
	for( int i = 0; i < kSteps; ++i )
	{
		const float height = kHeight * static_cast<float>( i + 1 );
		const float depth  = i == kSteps - 1 ? kTopEnd : kDepth;
		const Vec3  center( 0.0f, kFloorHeight + height * 0.5f, kDepth * static_cast<float>( i ) + ( depth - kDepth ) * 0.5f );
		Keep( AddLabBox( Vec3( kWidth, height, depth ), RigidTransform( center, Quat::V_Identity ), BodyType::Static ) );
	}

	const Vec3 top( 0.0f, kFloorHeight + kHeight * static_cast<float>( kSteps ), kDepth * static_cast<float>( kSteps ) );
	AddRagdoll( RigidTransform( top, Quat::V_Identity ), Vec3( 0.0f, 0.0f, -2.5f ), Vec3::V_Zero );
}

void JointScene::BuildCrowd()
{
	constexpr float kSpacing = 3.6f;
	for( int i = 0; i < m_CrowdAcross * m_CrowdAcross; ++i )
	{
		const float middle = static_cast<float>( m_CrowdAcross - 1 ) * 0.5f;
		const Vec3  place( ( static_cast<float>( i % m_CrowdAcross ) - middle ) * kSpacing, kFloorHeight, ( static_cast<float>( i / m_CrowdAcross ) - middle ) * kSpacing );
		if( i % 2 == 0 )
		{
			AddPyramid( place );
			continue;
		}

		// Note: Each one starts with a different turn, so they fall in different ways
		const Quat turn    = GetQuatFromEuler( Vec3( 0.0f, static_cast<float>( i ) * 70.0f, 0.0f ) );
		Entity&    ragdoll = Keep( AddLabRagdoll( RigidTransform( place, turn ) ) );
		ragdoll.GetActor()->SetVelocity( turn.Rotate( Vec3::V_Front ), Vec3::V_Zero );
	}
}

void JointScene::AddPyramid( const Vec3& place )
{
	constexpr int   kRows = 4;
	constexpr float kSize = 0.5f;
	for( int row = 0; row < kRows; ++row )
	{
		const int count = kRows - row;
		for( int i = 0; i < count; ++i )
		{
			const Vec3 offset( ( static_cast<float>( i ) - static_cast<float>( count - 1 ) * 0.5f ) * kSize * 1.1f, ( static_cast<float>( row ) + 0.5f ) * kSize, 0.0f );
			Keep( AddLabBox( Vec3( kSize, kSize, kSize ), RigidTransform( place + offset, Quat::V_Identity ) ) );
		}
	}
}

void JointScene::ThrowBall()
{
	constexpr float kMass   = 5.0f;
	constexpr float kRadius = 0.6f;

	AddMoving( AddLabSphere( kRadius, RigidTransform( Vec3( -8.0f, 0.0f, 0.0f ), Quat::V_Identity ) ), kMass ).SetLinearVelocity( Vec3( 15.0f, 2.0f, 0.0f ) );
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

	// Note: Each drop has a different turn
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
		// Note: The ends of a spring are meant to move apart, so it isn't an error
		if( joint->GetType() == JointType::Spring )
			continue;

		stretch = Max( stretch, joint->GetStretch().Length() );
	}
	return stretch;
}

void JointScene::Update()
{
	if( m_Crane != nullptr )
	{
		UpdateCrane();
	}
	if( m_Door != nullptr )
	{
		MoveDoor();
	}

	constexpr float kDropInterval = 2.0f;
	if( GetOpenSetup() == Setup::Platform && HasPassed( kDropInterval ) )
	{
		DropBall();
	}

	for( Entity* entity : m_Entities )
	{
		DrawLabEntity( *entity, GetLook() );
	}

	PhysicsDrawSettings settings;
	settings.bIslands = m_bShowIslands;
	settings.bJoints  = m_bDrawJoints;
	GetWorld().Editor_DebugDraw( settings );
	if( GetOpenSetup() == Setup::Hanging && ShowsDetails() )
	{
		m_Ragdoll->GetActor()->GetJoint( kLimbs[m_Limb].joint ).Editor_DebugDraw();
	}
}

void JointScene::DrawWindow()
{
	const Setup setup = GetOpenSetup();

	bool bStartAgain = false;
	if( setup == Setup::Chain || setup == Setup::FallingChain )
	{
		ImGui::SliderInt( "Links", &m_LinkCount, 1, 30 );
		bStartAgain = ImGui::IsItemDeactivatedAfterEdit();
	}
	if( setup == Setup::Chain )
	{
		ImGui::SliderFloat( "Weight", &m_Weight, 1.0f, 100.0f, "%.0f kg" );
		bStartAgain |= ImGui::IsItemDeactivatedAfterEdit();
	}
	if( setup == Setup::Crowd )
	{
		ImGui::SliderInt( "Groups across", &m_CrowdAcross, 1, 5 );
		bStartAgain = ImGui::IsItemDeactivatedAfterEdit();
	}
	if( setup == Setup::Hanging )
	{
		ImGui::SliderFloat( "Crane's speed", &m_CraneSpeed, 0.0f, 3.0f, "%.1f m/s" );
	}
	if( setup == Setup::Door )
	{
		DrawDoorSettings();
	}
	if( setup == Setup::Ragdoll )
	{
		DrawRagdollSettings();
	}
	if( setup == Setup::Platform )
	{
		DrawPlatformSettings();
	}
	if( setup == Setup::Table )
	{
		DrawTableSettings();
	}

	if( ImGui::Button( "Start again (F5)" ) || bStartAgain )
	{
		Build();
	}
	if( setup == Setup::Crowd )
	{
		ImGui::SameLine();
		if( ImGui::Button( "Throw a ball" ) )
		{
			ThrowBall();
		}
	}
	ImGui::SliderFloat( "Push", &m_Push, 0.0f, 100.0f, "%.1f kg m/s" );
	ImGui::SetItemTooltip( "Click a body to push it that hard where the click lands" );
	DrawPauseSettings();
	ImGui::Checkbox( "Draw joints", &m_bDrawJoints );
	ImGui::SetItemTooltip( "White lines go from each body's center to its joint, and the orange one shows what it can't hold" );
}

void JointScene::DrawDetails()
{
	if( GetOpenSetup() == Setup::Hanging )
	{
		DrawLimbSettings();
		ImGui::Separator();
	}
	DrawSleepSettings( m_bShowIslands );
	ImGui::Text( "Most stretched joint %.2f mm", GetMostStretched() * 1000.0f );
	ImGui::Text( "Step %.3f ms", GetWorld().Editor_GetStepCost() );
}

void JointScene::DrawLimbSettings()
{
	if( ImGui::BeginCombo( "Joint", kLimbs[m_Limb].name ) )
	{
		for( int i = 0; i < static_cast<int>( std::size( kLimbs ) ); ++i )
		{
			if( ImGui::Selectable( kLimbs[i].name, i == m_Limb ) )
			{
				SelectLimb( i );
			}
		}
		ImGui::EndCombo();
	}

	bool bChanged = ImGui::SliderFloat( "Cone", &m_Cone, 1.0f, 180.0f, "%.0f deg" );
	bChanged |= ImGui::SliderFloat( "Cone's lean", &m_ConeLean, -90.0f, 90.0f, "%.0f deg" );
	bChanged |= ImGui::SliderFloat( "Lowest twist", &m_LowestTwist, -180.0f, 0.0f, "%.0f deg" );
	bChanged |= ImGui::SliderFloat( "Highest twist", &m_HighestTwist, 0.0f, 180.0f, "%.0f deg" );
	bChanged |= ImGui::SliderFloat( "Friction", &m_Friction, 0.0f, 20.0f, "%.1f N m" );
	if( bChanged )
	{
		ApplyLimb();
	}
	const BallJoint& joint = static_cast<const BallJoint&>( m_Ragdoll->GetActor()->GetJoint( kLimbs[m_Limb].joint ) );
	ImGui::Text( "Leans %.1f deg, twisted %.1f deg", ToDegrees( joint.GetLean() ), ToDegrees( joint.GetTwist() ) );
}

void JointScene::DrawDoorSettings()
{
	bool bChanged = ImGui::SliderFloat( "Lowest angle", &m_LowestAngle, -300.0f, 0.0f, "%.0f deg" );
	bChanged |= ImGui::SliderFloat( "Highest angle", &m_HighestAngle, 0.0f, 300.0f, "%.0f deg" );
	bChanged |= ImGui::SliderFloat( "Friction", &m_DoorFriction, 0.0f, 20.0f, "%.1f N m" );
	bChanged |= ImGui::SliderFloat( "Motor speed", &m_MotorSpeed, 0.0f, 180.0f, "%.0f deg/s" );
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
