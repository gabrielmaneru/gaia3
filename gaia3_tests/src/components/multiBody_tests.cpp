#include "../physics/testActors.h"
#include "testHelpers.h"
#include "testHumanoid.h"
#include "testSkinning.h"

#include <app/app.h>
#include <app/components/animationComponent.h>
#include <app/components/modelComponent.h>
#include <app/components/physicsComponent.h>
#include <app/editor/inspector.h>
#include <app/scene/level.h>
#include <core/animation/clipDictionary.h>
#include <core/animation/clipSampling.h>
#include <core/gfx/model.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/model/modelSource.h>
#include <core/model/skeleton.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/compoundCollider.h>
#include <core/physics/colliderAsset.h>
#include <core/physics/contacts/contacts.h>
#include <core/physics/joints/ballJoint.h>
#include <core/physics/joints/springJoint.h>
#include <core/utils/containers.h>

#include <gtest/gtest.h>
#include <imgui.h>

#include <math.h>
#include <string>
#include <vector>

namespace
{
// Note: A model with the bones that a test gives it, as loading a file needs the GPU
class BonesModel : public Model
{
public:
	using Model::LinkInternal;
	using Model::m_Definition;
	using Model::m_Skeleton;
};

class BonesComponent : public ModelComponent
{
	RTTI_DECLARE_COMP( BonesComponent, ModelComponent )
public:
	const Model* GetModel() const override { return m_Model; }

	void SetModel( const BonesModel* model )
	{
		m_Model = model;
		GetOwner()->AssignSkeleton();
		GetOwner()->Trigger( ModelChanged() );
	}

private:
	const BonesModel* m_Model = nullptr;
};

// Note: The text of the component in the inspector, drawn by an ImGui without a window. The clipboard is only a string here, not the real one
std::string GetInspectorText( Component& component )
{
	static std::string s_Text;

	ImGui::CreateContext();
	ImGuiIO& io    = ImGui::GetIO();
	io.DisplaySize = ImVec2( 800.0f, 600.0f );
	io.IniFilename = nullptr;
	io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
	ImGui::GetPlatformIO().Platform_SetClipboardTextFn = []( ImGuiContext*, const char* text ) { s_Text = text; };

	ImGui::NewFrame();
	ImGui::Begin( "Inspector" );
	ImGui::LogToClipboard();
	component.Editor_DrawInspector();
	ImGui::LogFinish();
	ImGui::End();
	ImGui::Render();
	ImGui::DestroyContext();
	return s_Text;
}

// Note: A clip that keeps the first bone at a position
AnimationClip MakeHoldClip( const char* name, const Vec3& position )
{
	AnimationClip::Channel channel;
	channel.bone         = 0;
	channel.defaultValue = position;

	AnimationClip clip;
	clip.name = name;
	clip.layers.push_back( AnimationClip::Layer{ "BaseLayer", { channel } } );
	return clip;
}
} // namespace

RTTI_DEFINE_COMP( BonesComponent )

static PhysicsActor& GetActor( const PhysicsComponent& component )
{
	return *component.GetOwner()->GetActor();
}

// Entities with several bodies. Most tests use the engine's humanoid
class MultiBodyTests : public testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_TRUE( App::GetSession().Init( "", "", GAIA3_ASSETS_PATH ) );
		ASSERT_TRUE( ImportHumanoid( m_Source ) );
		ASSERT_TRUE( ColliderAsset::ReadFile( kHumanoidCollider, m_Data ) );
		m_Model.m_Definition.skeletonData = m_Source.skeleton;
		m_Model.m_Definition.dofData      = DofData( m_Source.skeleton );
		m_Model.m_Definition.skeletonName = "humanoid";
		SkeletonHierarchy hierarchy;
		ASSERT_TRUE( SkeletonAsset::ReadFile( kHumanoidSkeleton, hierarchy ) );
		ASSERT_EQ( m_Model.m_Definition.LinkSkeleton( hierarchy ), "" );
	}
	void TearDown() override
	{
		m_Level.ClearEntities();
		App::GetSession().Shutdown();
	}

	PhysicsComponent& AddRagdoll( const ScaledTransform& transform )
	{
		Entity* entity = m_Level.CreateEntity( "Ragdoll" );
		entity->SetTransform( transform );
		PhysicsComponent& physics = *entity->AddComponent<PhysicsComponent>();
		physics.SetBodyType( BodyType::Dynamic );
		physics.Editor_SetCompound( "humanoid" );
		entity->AddComponent<BonesComponent>()->SetModel( &m_Model );
		return physics;
	}

	void AddFloor()
	{
		Entity* floor = m_Level.CreateEntity( "Floor" );
		floor->SetPosition( Vec3( 0.0f, -0.5f, 0.0f ) );
		floor->AddComponent<PhysicsComponent>()->Editor_SetBox( Vec3( 20.0f, 1.0f, 20.0f ) );
	}

	// Note: A dictionary for the humanoid that isn't in a file. Its clips have the bones of m_Source
	shared<ClipDictionary> MakeClips( const std::vector<AnimationClip>& clips ) const
	{
		ClipDictionaryData data;
		data.skeleton      = "humanoid";
		data.library.clips = clips;
		for( const BoneData& bone : m_Source.skeleton.bones )
		{
			data.bones.push_back( bone.name );
		}
		shared<ClipDictionary> dictionary = new_shared<ClipDictionary>( "testClips.clips", ResourceState::New );
		dictionary->Build( data );
		EXPECT_TRUE( App::GetSession().GetResourceManager().LinkResource( *dictionary ) );
		return dictionary;
	}

	void RunSteps( int steps )
	{
		for( int i = 0; i < steps; ++i )
		{
			m_Level.Update( GetWorld().GetStepTime() );
		}
	}

	PhysicsWorld& GetWorld() { return m_Level.GetPhysicsWorld(); }

	// Note: Compares where the bone and the body of each shape put a point of the model
	void ExpectBonesOnBodies( PhysicsComponent& component, float tolerance )
	{
		Skeleton rest;
		rest.SetData( m_Source.skeleton );
		const Entity&   entity   = *component.GetOwner();
		const Skeleton* skeleton = entity.GetSkeleton();
		ASSERT_NE( skeleton, nullptr );
		for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
		{
			const u32  bone = m_Data.bodies[i].bone;
			const Vec3 point( 0.3f, 1.2f, -0.4f );
			const Vec3 byBone = TransformPoint( GetMatrix44FromScaledTransform( entity.GetTransform() ) * skeleton->GetObjectMatrix( bone ) * Inverse( rest.GetObjectMatrix( bone ) ), point );
			const Vec3 byBody = TransformPoint( GetActor( component ).GetInterpolatedBodyPose( i ), point * entity.GetScale() );
			EXPECT_TRUE( IsClose( byBone, byBody, tolerance ) ) << i;
		}
	}

	void ExpectBonesAtRest( PhysicsComponent& component )
	{
		Skeleton rest;
		rest.SetData( m_Source.skeleton );
		const Skeleton* skeleton = component.GetOwner()->GetSkeleton();
		ASSERT_NE( skeleton, nullptr );
		for( u32 bone = 0; bone < rest.GetBoneCount(); ++bone )
		{
			EXPECT_TRUE( IsClose( skeleton->GetObjectMatrix( bone ), rest.GetObjectMatrix( bone ), 1e-4f ) ) << bone;
		}
	}

	Level        m_Level;
	ModelSource  m_Source;
	BonesModel   m_Model;
	ColliderData m_Data;
};

TEST_F( MultiBodyTests, AnEntityIsTheSameAsAnActorMadeInCode )
{
	constexpr float      kMass = 74.0f;
	const RigidTransform place( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 20.0f, 40.0f, 10.0f ) ) );
	AddFloor();
	PhysicsComponent& component = AddRagdoll( ScaledTransform( place ) );
	component.SetMass( kMass );
	ASSERT_EQ( GetActor( component ).GetBodyCount(), m_Data.bodies.size() );
	ASSERT_EQ( GetActor( component ).GetJointCount(), m_Data.joints.size() );

	PhysicsWorld world;
	AddActor( world, new_unique<BoxCollider>( Vec3( 10.0f, 0.5f, 10.0f ) ), RigidTransform( Vec3( 0.0f, -0.5f, 0.0f ), Quat::V_Identity ), BodyType::Static );

	unique<CompoundCollider> compound = new_unique<CompoundCollider>();
	std::vector<u32>         bodies;
	for( u32 i = 0; i < m_Data.bodies.size(); ++i )
	{
		for( const ColliderShape& shape : m_Data.bodies[i].shapes )
		{
			RigidTransform   pose;
			unique<Collider> collider = MakeCollider( shape, Vec3::V_One, pose );
			compound->AddShape( std::move( collider ), pose, shape.density );
			bodies.push_back( i );
		}
	}
	PhysicsActor& actor = *world.CreateActor();
	actor.SetMass( kMass );
	actor.SetInterpolatedPose( place );
	actor.SetCollider( std::move( compound ), bodies );
	for( const ColliderJoint& joint : m_Data.joints )
	{
		actor.AddJoint( MakeJoint( joint, &actor, joint.first, &actor, joint.second, actor.GetLocalPose() ) );
	}
	actor.IgnoreOverlaps();

	for( int i = 0; i < 180; ++i )
	{
		RunSteps( 1 );
		world.Update( world.GetStepTime() );
	}
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		EXPECT_FLOAT_EQ( GetActor( component ).GetBody( i ).GetMass(), actor.GetBody( i ).GetMass() ) << i;
		EXPECT_TRUE( IsClose( GetActor( component ).GetBodyCentroid( i ), actor.GetBodyCentroid( i ), 1e-4f ) ) << i;
	}
	EXPECT_LT( GetActor( component ).GetCentroid().y, 0.5f );
}

// Note: So it doesn't need a skeleton until something moves it
TEST_F( MultiBodyTests, TheHumanoidAtRestIsAsBuilt )
{
	ModelDefinition definition;
	ModelDrawData   data;
	m_Source.Build( definition, data );
	Skeleton skeleton;
	skeleton.SetData( definition.skeletonData );
	MatrixPalette palette;
	definition.palette.GetPalette( skeleton, palette );
	EXPECT_FALSE( palette.IsEmpty() );
	EXPECT_TRUE( palette.IsIdentity( 1e-4f ) );
}

TEST_F( MultiBodyTests, ItsMassIsSharedByItsBodies )
{
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	component.SetMass( 80.0f );
	float mass = 0.0f;
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		mass += GetActor( component ).GetBody( i ).GetMass();
	}
	EXPECT_NEAR( mass, 80.0f, 1e-3f );
	EXPECT_GT( GetActor( component ).GetBody().GetMass(), 4.0f );
}

TEST_F( MultiBodyTests, EachBoneIsWhereItsBodyIs )
{
	AddFloor();
	const Quat        turn      = GetQuatFromEuler( Vec3( 30.0f, 70.0f, 0.0f ) );
	PhysicsComponent& component = AddRagdoll( ScaledTransform( Vec3( 1.0f, 2.0f, 3.0f ), turn, Vec3( 1.5f, 1.5f, 1.5f ) ) );
	ExpectBonesOnBodies( component, 1e-4f );

	ExpectBonesAtRest( component );

	RunSteps( 90 );
	EXPECT_LT( component.GetOwner()->GetPosition().y, 1.5f );
	ExpectBonesOnBodies( component, 1e-3f );

	// Note: Also between two steps
	m_Level.Update( GetWorld().GetStepTime() * 0.4f );
	ExpectBonesOnBodies( component, 1e-3f );
}

TEST_F( MultiBodyTests, AStretchedOneKeepsItsBonesAndJoints )
{
	PhysicsComponent& component = AddRagdoll( ScaledTransform( Vec3::V_Zero, Quat::V_Identity, Vec3( 2.0f, 1.0f, 1.5f ) ) );
	ExpectBonesOnBodies( component, 1e-4f );
	component.SetLocalPose( RigidTransform( Vec3( 0.5f, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) ) );
	for( u32 i = 0; i < GetActor( component ).GetJointCount(); ++i )
	{
		const Joint& joint = GetActor( component ).GetJoint( i );
		EXPECT_TRUE( IsClose( joint.GetFirstWorldFrame().position, joint.GetSecondWorldFrame().position, 1e-5f ) );
	}

	// Note: A local pose only moves the collider, so the bones are still at rest
	ExpectBonesAtRest( component );
}

TEST_F( MultiBodyTests, TheEntityTakesAllItsBodiesWithItAsTheyAre )
{
	AddFloor();
	PhysicsComponent& component = AddRagdoll( ScaledTransform( Vec3( 0.0f, 0.5f, 0.0f ), Quat::V_Identity, Vec3::V_One ) );
	RunSteps( 60 );
	std::vector<RigidTransform> before;
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		before.push_back( Inverse( GetActor( component ).GetBodyPose( 0 ) ) * GetActor( component ).GetBodyPose( i ) );
	}

	component.GetOwner()->SetPosition( Vec3( 5.0f, 6.0f, 7.0f ) );
	component.GetOwner()->SetRotation( GetQuatFromEuler( Vec3( 10.0f, 80.0f, 30.0f ) ) );
	EXPECT_TRUE( IsClose( GetActor( component ).GetInterpolatedBodyPose( 0 ).position, Vec3( 5.0f, 6.0f, 7.0f ), 1e-4f ) );
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		const RigidTransform after = Inverse( GetActor( component ).GetBodyPose( 0 ) ) * GetActor( component ).GetBodyPose( i );
		EXPECT_TRUE( IsClose( after.position, before[i].position, 5e-3f ) ) << i;
	}
}

TEST_F( MultiBodyTests, ItStartsMovingAsOneSolid )
{
	GetWorld().SetGravity( Vec3::V_Zero );
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	const Vec3        centroid  = GetActor( component ).GetCentroid();
	const Vec3        linear( 1.0f, 2.0f, 3.0f );
	const Vec3        angular( 0.0f, 0.0f, 2.0f );
	GetActor( component ).SetVelocity( linear, angular );
	std::vector<Vec3> velocities;
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		EXPECT_TRUE( IsClose( GetActor( component ).GetBodyVelocityAt( i, centroid ), linear, 1e-4f ) ) << i;
		velocities.push_back( GetActor( component ).GetBodyLinearVelocity( i ) );
	}

	// Note: The same with the initial velocities, which are only used in the first step
	GetActor( component ).SetVelocity( Vec3::V_Zero, Vec3::V_Zero );
	component.SetInitialLinearVelocity( linear );
	component.SetInitialAngularVelocity( angular );
	RunSteps( 1 );
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		EXPECT_TRUE( IsClose( GetActor( component ).GetBodyLinearVelocity( i ), velocities[i], 0.1f ) ) << i;
	}
	RunSteps( 59 );
	EXPECT_TRUE( IsClose( GetActor( component ).GetCentroid(), centroid + linear, 2e-2f ) );
}

// Note: Tested in several poses of a fall, with the velocity that it has there
TEST_F( MultiBodyTests, APushMovesTheWholeAsOneSolid )
{
	GetWorld().SetCanSleep( false );
	AddFloor();
	PhysicsActor& actor        = GetActor( AddRagdoll( ScaledTransform( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 60.0f, 20.0f, 0.0f ) ), Vec3::V_One ) ) );
	const auto    getTurningFn = [&actor]() {
		Vec3 momentum = Vec3::V_Zero;
		for( u32 i = 0; i < actor.GetBodyCount(); ++i )
		{
			const RigidBody& body = actor.GetBody( i );
			const Quat       axes = actor.GetBodyPose( i ).rotation * body.GetInertiaAxes();
			momentum += axes.Rotate( axes.Inverse().Rotate( actor.GetBodyAngularVelocity( i ) ) * body.GetInertia() );
			momentum += Cross( actor.GetBodyCentroid( i ) - actor.GetCentroid(), actor.GetBodyLinearVelocity( i ) * Scalar( body.GetMass() ) );
		}
		return momentum;
	};

	actor.SetMass( 75.0f );
	const Vec3  impulse( 30.0f, 10.0f, -20.0f );
	const float mass = actor.GetMass();
	const u32   last = actor.GetBodyCount() - 1;
	for( int pose = 0; pose < 6; ++pose )
	{
		SCOPED_TRACE( pose );
		RunSteps( 15 );
		const Vec3        hand    = actor.GetBodyCentroid( last );
		const Vec3        added   = Cross( hand - actor.GetCentroid(), impulse );
		const Vec3        linear  = actor.GetLinearVelocity();
		const Vec3        turning = getTurningFn();
		std::vector<Vec3> between;
		for( u32 i = 0; i < actor.GetJointCount(); ++i )
		{
			const Joint& joint = actor.GetJoint( i );
			const Vec3   place = joint.GetSecondWorldFrame().position;
			between.push_back( actor.GetBodyVelocityAt( joint.GetSecond()->GetIndex(), place ) - actor.GetBodyVelocityAt( joint.GetFirst()->GetIndex(), place ) );
		}

		actor.ApplyImpulseAt( impulse, hand );
		EXPECT_TRUE( IsClose( actor.GetLinearVelocity(), linear + impulse / Scalar( mass ), 1e-3f ) );
		EXPECT_TRUE( IsClose( getTurningFn(), turning + added, 0.02f ) );
		for( u32 i = 0; i < actor.GetJointCount(); ++i )
		{
			// Note: The joints don't have anything to correct
			const Joint& joint = actor.GetJoint( i );
			const Vec3   place = joint.GetSecondWorldFrame().position;
			EXPECT_TRUE( IsClose( actor.GetBodyVelocityAt( joint.GetSecond()->GetIndex(), place ) - actor.GetBodyVelocityAt( joint.GetFirst()->GetIndex(), place ), between[i], 2e-3f ) ) << i;
		}
	}

	// Note: A force during one step, without gravity
	GetWorld().SetGravity( Vec3::V_Zero );
	actor.SetInterpolatedPose( RigidTransform( Vec3( 0.0f, 10.0f, 0.0f ), actor.GetPose().rotation ) );
	actor.SetVelocity( Vec3::V_Zero, Vec3::V_Zero );
	RunSteps( 1 );
	const Vec3 linear  = actor.GetLinearVelocity();
	const Vec3 turning = getTurningFn();
	const Vec3 hand    = actor.GetBodyCentroid( last );
	const Vec3 added   = Cross( hand - actor.GetCentroid(), impulse );
	actor.AddForceAt( impulse / Scalar( GetWorld().GetStepTime() ), hand );
	RunSteps( 1 );
	EXPECT_TRUE( IsClose( actor.GetLinearVelocity(), linear + impulse / Scalar( mass ), 1e-2f ) );
	EXPECT_TRUE( IsClose( getTurningFn(), turning + added, added.Length() * 0.02f ) );
}

// Note: Almost 50 turns per second. The joints used to push it faster and faster, until its pose wasn't valid
TEST_F( MultiBodyTests, ARagdollThatSpinsVeryFastDoesntBlowUp )
{
	for( int run = 0; run < 8; ++run )
	{
		SCOPED_TRACE( run );
		const Quat    rotation = GetQuatFromEuler( Vec3( 60.0f, 17.0f * static_cast<float>( run ), 5.0f * static_cast<float>( run ) ) );
		PhysicsActor& actor    = GetActor( AddRagdoll( ScaledTransform( Vec3::V_Zero, rotation, Vec3::V_One ) ) );
		actor.SetMass( 75.0f );
		RunSteps( 10 );
		actor.SetVelocity( Vec3::V_Zero, Vec3( 300.0f, 150.0f, -90.0f ) );
		RunSteps( 60 );
		for( u32 i = 0; i < actor.GetBodyCount(); ++i )
		{
			EXPECT_LT( actor.GetBodyLinearVelocity( i ).Length(), 200.0f ) << i;
			EXPECT_LT( actor.GetBodyCentroid( i ).Distance( actor.GetCentroid() ), 2.0f ) << i;
		}
		m_Level.ClearEntities();
	}
}

TEST_F( MultiBodyTests, ACapsuleThatBecomesARagdollKeepsItsSpeed )
{
	GetWorld().SetGravity( Vec3::V_Zero );
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	const RigidBody*  first     = &GetActor( component ).GetBody();
	component.Editor_SetCapsule( 0.3f, 1.8f );
	EXPECT_EQ( GetActor( component ).GetBodyCount(), 1u );
	EXPECT_EQ( GetActor( component ).GetJointCount(), 0u );
	EXPECT_EQ( GetWorld().GetBodies().size(), 1u );
	EXPECT_TRUE( GetWorld().GetJoints().empty() );
	EXPECT_FALSE( GetActor( component ).MovesBones() );
	EXPECT_EQ( component.GetOwner()->GetSkeleton(), nullptr );
	EXPECT_FLOAT_EQ( GetActor( component ).GetBody().GetMass(), 1.0f );

	component.SetInitialLinearVelocity( Vec3( 0.0f, 0.0f, -4.0f ) );
	RunSteps( 10 );
	component.Editor_SetCompound( "humanoid" );
	EXPECT_EQ( &GetActor( component ).GetBody(), first );
	ASSERT_EQ( GetActor( component ).GetBodyCount(), m_Data.bodies.size() );
	RunSteps( 1 );
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		EXPECT_TRUE( IsClose( GetActor( component ).GetBodyLinearVelocity( i ), Vec3( 0.0f, 0.0f, -4.0f ), 1e-2f ) ) << i;
	}
}

TEST_F( MultiBodyTests, RemovingItLeavesNothingInTheWorld )
{
	Entity& entity = *AddRagdoll( ScaledTransform() ).GetOwner();
	RunSteps( 5 );
	EXPECT_EQ( GetWorld().GetJoints().size(), m_Data.joints.size() );
	ASSERT_TRUE( entity.RemoveComponent<PhysicsComponent>() );
	EXPECT_TRUE( GetWorld().GetBodies().empty() );
	EXPECT_TRUE( GetWorld().GetJoints().empty() );
	RunSteps( 2 );

	AddRagdoll( ScaledTransform() );
	RunSteps( 2 );
	m_Level.ClearEntities();
	EXPECT_TRUE( GetWorld().GetBodies().empty() );
}

TEST_F( MultiBodyTests, AJointToOneOfItsBodiesHoldsThroughItsChanges )
{
	constexpr u32     kBody     = 5;
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	PhysicsActor&     ragdoll   = GetActor( component );
	Entity&           entity    = *m_Level.CreateEntity( "Prop" );
	PhysicsComponent& prop      = *entity.AddComponent<PhysicsComponent>();
	prop.SetBodyType( BodyType::Dynamic );
	prop.SetMass( 0.5f );

	// Note: The bodies ignore each other here, or the limbs would push it out of its place
	CollisionFlags flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Ignore );
	prop.SetCollisionFlags( flags );
	entity.SetPosition( ragdoll.GetBodyCentroid( kBody ) );

	const RigidTransform place( entity.GetPosition(), Quat::V_Identity );
	const BallJoint&     joint = ragdoll.AddChild( *entity.GetActor(), new_unique<BallJoint>( &ragdoll, kBody, entity.GetActor(), 0, GetPlaceForJoint( &ragdoll, nullptr, place ) ) );
	RunSteps( 30 );
	EXPECT_LT( ( joint.GetSecondWorldFrame().position - joint.GetFirstWorldFrame().position ).Length(), 0.01f );

	component.GetOwner()->SetScale( Vec3::V_One * Scalar( 1.5f ) );
	component.Editor_SetCompound( "humanoid" );
	EXPECT_EQ( entity.GetActor()->GetParent(), &ragdoll );
	EXPECT_EQ( joint.GetFirst(), &ragdoll.GetBody( kBody ) );
	EXPECT_EQ( GetWorld().GetJoints().size(), m_Data.joints.size() + 1 );
	RunSteps( 60 );
	EXPECT_LT( ( joint.GetSecondWorldFrame().position - joint.GetFirstWorldFrame().position ).Length(), 0.01f );

	component.Editor_SetCapsule( 0.3f, 1.8f );
	EXPECT_EQ( entity.GetActor()->GetParent(), nullptr );
	EXPECT_TRUE( GetWorld().GetJoints().empty() );
	RunSteps( 2 );
}

// Note: Like Play and Stop do
TEST_F( MultiBodyTests, ASnapshotBringsItBackAtRest )
{
	AddRagdoll( ScaledTransform( Vec3( 0.0f, 3.0f, 0.0f ), Quat::V_Identity, Vec3::V_One ) );
	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	std::vector<Vec3> first;
	for( int run = 0; run < 2; ++run )
	{
		ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
		ASSERT_EQ( GetWorld().GetBodies().size(), m_Data.bodies.size() );
		EXPECT_EQ( GetWorld().GetJoints().size(), m_Data.joints.size() );
		for( const RigidBody* body : GetWorld().GetBodies() )
		{
			EXPECT_TRUE( IsClose( body->GetActor()->GetBodyPose( body->GetIndex() ).position, Vec3( 0.0f, 3.0f, 0.0f ), 1e-5f ) );
		}
		RunSteps( 30 );
		for( const RigidBody* body : GetWorld().GetBodies() )
		{
			const Vec3 centroid = body->GetActor()->GetBodyCentroid( body->GetIndex() );
			if( run == 0 )
			{
				first.push_back( centroid );
				continue;
			}
			EXPECT_TRUE( Contains( first, centroid ) );
		}
	}
}

TEST_F( MultiBodyTests, AStaticOrKinematicOneStaysTogether )
{
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	component.SetBodyType( BodyType::Static );
	RunSteps( 10 );
	EXPECT_TRUE( component.GetOwner()->GetPosition() == Vec3::V_Zero );
	component.SetBodyType( BodyType::Kinematic );
	GetActor( component ).SetVelocity( Vec3::V_Right, Vec3( 0.0f, 1.0f, 0.0f ) );
	RunSteps( 30 );
	ExpectBonesOnBodies( component, 1e-3f );
	for( u32 i = 0; i < GetActor( component ).GetBodyCount(); ++i )
	{
		EXPECT_TRUE( GetActor( component ).GetBodyAngularVelocity( i ) == Vec3( 0.0f, 1.0f, 0.0f ) );
	}
}

TEST_F( MultiBodyTests, ARayFindsTheBodyItHits )
{
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	AddFloor();
	RunSteps( 40 );
	PhysicsActor& actor = GetActor( component );
	for( u32 i = 0; i < actor.GetBodyCount(); ++i )
	{
		const Vec3 above = actor.GetBodyCentroid( i ) + Vec3( 0.0f, 5.0f, 0.0f );
		QueryHit   hit;
		ASSERT_TRUE( GetWorld().Raycast( Ray( above, Vec3::V_Down ), 10.0f, hit ) );
		EXPECT_EQ( hit.actor, &actor );
		EXPECT_EQ( Entity::FromActor( hit.actor ), component.GetOwner() );

		// Note: The distance to the nearest shape, each one placed by its body
		float nearest = 10.0f;
		u32   found   = 0;
		for( u32 shape = 0; shape < actor.GetShapeCount(); ++shape )
		{
			RayHit shapeHit;
			if( RaycastTransformed( actor.GetCollider().GetShape( shape ), actor.GetBodyPose( actor.GetBodyOfShape( shape ).GetIndex() ) * actor.GetShapePose( shape ), Ray( above, Vec3::V_Down ), nearest, shapeHit ) )
			{
				nearest = shapeHit.distance;
				found   = shape;
			}
		}
		EXPECT_EQ( hit.shape, found );
		EXPECT_NEAR( hit.distance, nearest, 1e-4f );
	}
}

TEST_F( MultiBodyTests, TheCompoundIsWhereItsBodiesAre )
{
	AddFloor();
	PhysicsComponent& component = AddRagdoll( ScaledTransform( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 60.0f, 20.0f, 0.0f ) ), Vec3::V_One ) );
	PhysicsActor&     actor     = GetActor( component );
	const float       mass      = actor.GetBody( 3 ).GetMass();
	RunSteps( 45 );

	// Note: Also tested right after moving it
	for( int moved = 0; moved < 2; ++moved )
	{
		BoundingBox bounds;
		for( u32 i = 0; i < actor.GetShapeCount(); ++i )
		{
			const RigidTransform byBody     = actor.GetBodyPose( actor.GetBodyOfShape( i ).GetIndex() ) * actor.GetShapePose( i );
			const RigidTransform byCollider = actor.GetCollider().FindShapePose( actor.GetBodyPose( 0 ), i );
			EXPECT_TRUE( IsClose( byBody.position, byCollider.position, 1e-5f ) ) << i;
			EXPECT_NEAR( fabsf( byBody.rotation.Dot( byCollider.rotation ) ), 1.0f, 1e-5f ) << i;
			bounds.Add( GetTransformedBounds( actor.GetCollider().GetShape( i ), byBody ) );
		}
		const BoundingBox found = GetTransformedBounds( actor.GetCollider(), actor.GetBodyPose( 0 ) );
		EXPECT_TRUE( IsClose( found.min, bounds.min, 1e-3f ) );
		EXPECT_TRUE( IsClose( found.max, bounds.max, 1e-3f ) );
		component.GetOwner()->SetPosition( Vec3( 5.0f, 3.0f, -2.0f ) );
	}

	// Note: In a bent pose, each body still has the same shapes
	actor.SetMass( actor.GetMass() );
	EXPECT_FLOAT_EQ( actor.GetBody( 3 ).GetMass(), mass );
}

TEST_F( MultiBodyTests, ARagdollInAZoneIsOneCollision )
{
	struct Listener : public EventListener
	{
		explicit Listener( Entity* entity )
		{
			Subscribe( entity, &Listener::OnStarted );
			Subscribe( entity, &Listener::OnEnded );
		}
		~Listener() { UnsubscribeAll(); }

		void OnStarted( const CollisionStarted& event ) { started.push_back( event.entityId ); }
		void OnEnded( const CollisionEnded& event ) { ended.push_back( event.entityId ); }

		std::vector<u64> started;
		std::vector<u64> ended;
	};

	GetWorld().SetGravity( Vec3::V_Zero );
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	Entity*           zone      = m_Level.CreateEntity( "Zone" );
	CollisionFlags    flags;
	flags.SetResponse( CollisionFlags::kAll, CollisionResponse::Detect );
	zone->AddComponent<PhysicsComponent>()->Editor_SetSphere( 3.0f );
	zone->GetComponent<PhysicsComponent>()->SetCollisionFlags( flags );
	Listener onZone( zone );
	Listener onRagdoll( component.GetOwner() );
	RunSteps( 5 );
	EXPECT_EQ( onZone.started, std::vector<u64>{ component.GetOwner()->GetId() } );
	EXPECT_EQ( onRagdoll.started, std::vector<u64>{ zone->GetId() } );

	// Note: Another shape of any of them continues the same collision, and one body that touches is enough
	zone->GetComponent<PhysicsComponent>()->Editor_SetSphere( 0.01f );
	const u32 last = GetActor( component ).GetBodyCount() - 1;
	zone->SetPosition( GetActor( component ).GetBodyCentroid( last ) );
	RunSteps( 1 );
	EXPECT_EQ( onZone.started.size(), 1u );
	EXPECT_TRUE( onZone.ended.empty() );

	zone->SetPosition( Vec3( 0.0f, 20.0f, 0.0f ) );
	RunSteps( 5 );
	EXPECT_EQ( onZone.ended, std::vector<u64>{ component.GetOwner()->GetId() } );
	EXPECT_EQ( onRagdoll.ended, std::vector<u64>{ zone->GetId() } );
}

TEST_F( MultiBodyTests, ARagdollSleepsAndWakesAsOne )
{
	AddFloor();
	PhysicsComponent& component = AddRagdoll( ScaledTransform( Vec3( 0.0f, 0.5f, 0.0f ), Quat::V_Identity, Vec3::V_One ) );
	RunSteps( 900 );
	ASSERT_EQ( GetWorld().Editor_GetAsleepCount(), m_Data.bodies.size() );
	const ScaledTransform asleep = component.GetOwner()->GetTransform();
	RunSteps( 300 );
	EXPECT_TRUE( component.GetOwner()->GetPosition() == asleep.position );
	EXPECT_TRUE( component.GetOwner()->GetRotation() == asleep.rotation );

	GetActor( component ).ApplyBodyImpulse( GetActor( component ).GetBodyCount() - 1, Vec3( 0.0f, 5.0f, 0.0f ) );
	RunSteps( 1 );
	EXPECT_EQ( GetWorld().Editor_GetAsleepCount(), 0u );
}

TEST_F( MultiBodyTests, ARagdollFarFromTheOriginRestsAsWell )
{
	const Vec3 far( 8192.0f, 0.0f, -8192.0f );
	Entity*    floor = m_Level.CreateEntity( "Floor" );
	floor->SetPosition( far + Vec3( 0.0f, -0.5f, 0.0f ) );
	floor->AddComponent<PhysicsComponent>()->Editor_SetBox( Vec3( 20.0f, 1.0f, 20.0f ) );
	PhysicsActor& actor = GetActor( AddRagdoll( ScaledTransform( far + Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 40.0f, 0.0f, 30.0f ) ), Vec3::V_One ) ) );
	RunSteps( 420 );
	EXPECT_TRUE( actor.IsAsleep() );
	for( u32 i = 0; i < actor.GetJointCount(); ++i )
	{
		EXPECT_LT( actor.GetJoint( i ).GetStretch().Length(), 0.0015f ) << i;
	}
}

// Note: Only the actor changes the bodies when it is placed
TEST_F( MultiBodyTests, PlacingARagdollDoesntTouchItsBodies )
{
	AddFloor();
	PhysicsActor& actor = GetActor( AddRagdoll( ScaledTransform( Vec3( 0.0f, 1.0f, 0.0f ), GetQuatFromEuler( Vec3( 40.0f, 0.0f, 30.0f ) ), Vec3::V_One ) ) );
	RunSteps( 45 );

	std::vector<RigidTransform> places;
	std::vector<Vec3>           velocities;
	for( u32 i = 0; i < actor.GetBodyCount(); ++i )
	{
		places.push_back( actor.GetBody( i ).GetLocalPose() );
		velocities.push_back( actor.GetBodyLinearVelocity( i ) );
	}
	for( int i = 0; i < 100; ++i )
	{
		actor.SetInterpolatedPose( RigidTransform( Vec3( static_cast<float>( i ), 50.0f, 3.0f ), GetQuatFromEuler( Vec3( 10.0f, static_cast<float>( i ) * 7.0f, 0.0f ) ) ) );
	}
	for( u32 i = 0; i < actor.GetBodyCount(); ++i )
	{
		EXPECT_EQ( actor.GetBody( i ).GetLocalPose(), places[i] ) << i;
		EXPECT_TRUE( IsClose( actor.GetBodyLinearVelocity( i ), velocities[i], 1e-3f ) ) << i;
	}
}

TEST_F( MultiBodyTests, ARagdollInTheAirKeepsItsMomentum )
{
	GetWorld().SetGravity( Vec3::V_Zero );
	GetWorld().SetCanSleep( false );
	PhysicsActor& actor = GetActor( AddRagdoll( ScaledTransform() ) );
	RunSteps( 1 );
	actor.SetVelocity( Vec3( 0.5f, 1.0f, -0.25f ), Vec3( 1.0f, 2.0f, 0.5f ) );

	// Note: The angular momentum around the center of mass of the whole actor
	const auto getTurningFn = [&actor]() {
		Vec3 momentum = Vec3::V_Zero;
		for( u32 i = 0; i < actor.GetBodyCount(); ++i )
		{
			const RigidBody& body = actor.GetBody( i );
			const Quat       axes = actor.GetBodyPose( i ).rotation * body.GetInertiaAxes();
			momentum += axes.Rotate( axes.Inverse().Rotate( actor.GetBodyAngularVelocity( i ) ) * body.GetInertia() );
			momentum += Cross( actor.GetBodyCentroid( i ) - actor.GetCentroid(), actor.GetBodyLinearVelocity( i ) * Scalar( body.GetMass() ) );
		}
		return momentum;
	};
	const Vec3 start   = actor.GetCentroid();
	const Vec3 turning = getTurningFn();
	RunSteps( 1200 );
	EXPECT_TRUE( IsClose( actor.GetCentroid() - start, Vec3( 10.0f, 20.0f, -5.0f ), 0.05f ) );

	// Note: The joints take a small part of it
	EXPECT_LT( ( getTurningFn() - turning ).Length(), 0.04f * turning.Length() );
}

TEST_F( MultiBodyTests, WhetherItsBodiesCollideIsSaved )
{
	EXPECT_TRUE( GetActor( AddRagdoll( ScaledTransform() ) ).SelfCollides() );
	LevelSnapshot snapshot;
	m_Level.GetEntities()[0]->GetComponent<PhysicsComponent>()->SetSelfCollides( false );
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
	EXPECT_FALSE( m_Level.GetEntities()[0]->GetActor()->SelfCollides() );
}

TEST_F( MultiBodyTests, WhetherItCanSleepIsSaved )
{
	AddFloor();
	AddRagdoll( ScaledTransform() ).SetCanSleep( false );
	LevelSnapshot snapshot;
	ASSERT_TRUE( m_Level.TakeSnapshot( snapshot ) );
	ASSERT_TRUE( m_Level.RestoreSnapshot( snapshot ) );
	RunSteps( 900 );
	EXPECT_EQ( GetWorld().GetBodies().size(), m_Data.bodies.size() + 1 );
	EXPECT_EQ( GetWorld().Editor_GetAsleepCount(), 0u );
}

// Note: The entity is changed like the inspector and the gizmo do it
TEST_F( MultiBodyTests, ChangingTheFloorsEntityWakesWhatIsOnIt )
{
	Entity* floor = m_Level.CreateEntity( "Floor" );
	floor->SetPosition( Vec3( 0.0f, -0.5f, 0.0f ) );
	PhysicsComponent& floorCollider = *floor->AddComponent<PhysicsComponent>();
	floorCollider.Editor_SetBox( Vec3( 20.0f, 1.0f, 20.0f ) );
	Entity* box = m_Level.CreateEntity( "Box" );
	box->SetPosition( Vec3( 0.0f, 0.5f, 0.0f ) );
	PhysicsComponent& boxPhysics = *box->AddComponent<PhysicsComponent>();
	boxPhysics.SetBodyType( BodyType::Dynamic );
	const RigidBody& body = GetActor( boxPhysics ).GetBody();

	for( int change = 0; change < 6; ++change )
	{
		RunSteps( 240 );
		ASSERT_TRUE( body.IsAsleep() ) << change;
		switch( change )
		{
		case 0:
			floorCollider.SetFriction( 0.2f );
			break;
		case 1:
			floor->SetScale( Vec3( 0.5f, 1.0f, 0.5f ) );
			break;
		case 2:
			floor->SetRotation( GetQuatFromEuler( Vec3( 0.0f, 10.0f, 0.0f ) ) );
			break;
		case 3:
			boxPhysics.SetRestitution( 0.1f );
			break;
		case 4:
			floor->SetPosition( Vec3( 0.0f, -1.5f, 0.0f ) );
			break;
		case 5:
			m_Level.RemoveEntity( floor->GetId() );
			break;
		}
		EXPECT_FALSE( body.IsAsleep() ) << change;
		if( change == 4 )
		{
			RunSteps( 120 );
			EXPECT_NEAR( box->GetPosition().y, -0.5f, 0.02f );
		}
	}
	RunSteps( 60 );
	EXPECT_LT( box->GetPosition().y, -3.0f );
}

TEST_F( MultiBodyTests, ASleepingRagdollHasItsBonesInANewModel )
{
	AddFloor();
	PhysicsComponent& component = AddRagdoll( ScaledTransform( Vec3( 0.0f, 0.5f, 0.0f ), Quat::V_Identity, Vec3::V_One ) );
	Entity&           entity    = *component.GetOwner();
	RunSteps( 900 );
	ASSERT_EQ( GetWorld().Editor_GetAsleepCount(), m_Data.bodies.size() );
	ExpectBonesOnBodies( component, 1e-3f );
	const Skeleton* skeleton = entity.GetSkeleton();
	BonesComponent& bones    = *entity.GetComponent<BonesComponent>();

	// Note: The bones are assigned at once, as nothing updates them while the game is paused
	BonesModel copy;
	copy.m_Definition = m_Model.m_Definition;
	bones.SetModel( &copy );
	EXPECT_EQ( entity.GetSkeleton(), skeleton );
	EXPECT_EQ( skeleton->GetData(), &copy.m_Definition.skeletonData );
	ExpectBonesOnBodies( component, 1e-3f );

	// Note: A model with fewer bones, and one without any
	BonesModel small;
	small.m_Definition.skeletonData.bones.push_back( BoneData{ "Only" } );
	small.m_Definition.dofData = DofData( small.m_Definition.skeletonData );
	bones.SetModel( &small );
	EXPECT_EQ( entity.GetSkeleton(), skeleton );
	EXPECT_EQ( skeleton->GetBoneCount(), 1u );
	RunSteps( 2 );
	bones.SetModel( nullptr );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
	RunSteps( 2 );
	bones.SetModel( &m_Model );
	ExpectBonesOnBodies( component, 1e-3f );
}

TEST_F( MultiBodyTests, TheSkeletonChangesHandsInItsPose )
{
	GetWorld().SetGravity( Vec3::V_Zero );
	const Vec3 first( 1.0f, 2.0f, 3.0f );
	const Vec3 second( 4.0f, 5.0f, 6.0f );
	Entity&    entity = *m_Level.CreateEntity( "Animated" );
	entity.AddComponent<BonesComponent>()->SetModel( &m_Model );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
	AnimationComponent& animation = *entity.AddComponent<AnimationComponent>();
	animation.SetClips( MakeClips( { MakeHoldClip( "first", first ), MakeHoldClip( "second", second ) } ) );
	const Skeleton* skeleton = entity.GetSkeleton();
	ASSERT_NE( skeleton, nullptr );

	animation.SetAnimation( "first" );
	RunSteps( 1 );
	EXPECT_EQ( skeleton->GetPose().bones[0].position, first );

	// Note: With a capsule, the bones are exactly the ones of the animation
	PhysicsComponent& component = *entity.AddComponent<PhysicsComponent>();
	component.SetBodyType( BodyType::Dynamic );
	component.Editor_SetCapsule( 0.3f, 1.8f );
	EXPECT_EQ( entity.GetSkeleton(), skeleton );
	EXPECT_EQ( skeleton->GetPose().bones[0].position, first );
	animation.SetAnimation( "second" );
	RunSteps( 1 );
	SkeletonPose pose      = m_Source.skeleton.GetRestPose();
	pose.bones[0].position = second;
	Skeleton alone;
	alone.SetData( m_Source.skeleton );
	alone.SetPose( pose );
	for( u32 bone = 0; bone < alone.GetBoneCount(); ++bone )
	{
		EXPECT_TRUE( IsClose( skeleton->GetObjectMatrix( bone ), alone.GetObjectMatrix( bone ), 1e-7f ) ) << bone;
	}

	// Note: A ragdoll starts at rest, for any pose of the animation
	component.Editor_SetCompound( "humanoid" );
	EXPECT_EQ( entity.GetSkeleton(), skeleton );
	ExpectBonesAtRest( component );
	GetActor( component ).SetBodyLinearVelocity( 1, Vec3::V_Right );
	RunSteps( 20 );
	ExpectBonesOnBodies( component, 1e-3f );

	// Note: Without the ragdoll the bones follow the animation again, starting from the ragdoll's last pose
	const Matrix44 last = skeleton->GetObjectMatrix( m_Data.bodies[1].bone );
	ASSERT_TRUE( entity.RemoveComponent<PhysicsComponent>() );
	EXPECT_EQ( entity.GetSkeleton(), skeleton );
	EXPECT_TRUE( IsClose( skeleton->GetObjectMatrix( m_Data.bodies[1].bone ), last, 1e-7f ) );
	ASSERT_TRUE( entity.RemoveComponent<AnimationComponent>() );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
}

TEST_F( MultiBodyTests, TheListOfBonesShowsTheirHierarchy )
{
	const SkeletonData& data       = m_Source.skeleton;
	const auto          getLabelFn = [&data]( const char* bone ) { return Inspector::GetBoneLabel( data, data.FindBone( bone ) ); };
	const size_t        spaces     = getLabelFn( "Chest" ).find( "Chest" );
	EXPECT_GT( spaces, 0u );
	EXPECT_EQ( getLabelFn( "Pelvis" ), "Pelvis" );
	EXPECT_EQ( getLabelFn( "Thigh.L" ), std::string( spaces, ' ' ) + "Thigh.L" );
	EXPECT_EQ( getLabelFn( "Hand.R" ), std::string( 4 * spaces, ' ' ) + "Hand.R" );
}

TEST_F( MultiBodyTests, ALayerPlaysOverTheAnimation )
{
	Entity& entity = *m_Level.CreateEntity( "Animated" );
	entity.AddComponent<BonesComponent>();
	AnimationComponent& animation = *entity.AddComponent<AnimationComponent>();
	animation.SetClips( "humanoid" );
	animation.PlayLayer( "wave", "UpperArm.R", true, 0.0f );
	EXPECT_FALSE( animation.GetLayer().IsPlaying() );

	entity.GetComponent<BonesComponent>()->SetModel( &m_Model );
	const SkeletonData& data        = m_Source.skeleton;
	const u32           arm         = data.FindBone( "UpperArm.R" );
	const auto          expectArmFn = [&]( const SkeletonPose& base, double waveSeconds ) {
		const SkeletonPose wave = GetClipPose( *m_Source.animationLib.FindClip( "wave" ), waveSeconds, data );
		for( u32 bone = 0; bone < data.GetBoneCount(); ++bone )
		{
			const SkeletonPose& expected = bone >= arm && bone < data.bones[arm].end ? wave : base;
			EXPECT_EQ( entity.GetSkeleton()->GetPose().bones[bone].rotation, expected.bones[bone].rotation ) << data.bones[bone].name;
		}
	};
	const auto getClipFn = [&]( const char* clip, double seconds ) { return GetClipPose( *m_Source.animationLib.FindClip( clip ), seconds, data ); };

	// Note: Setting the time only changes the base
	animation.SetAnimation( "walk" );
	animation.PlayLayer( "wave", "UpperArm.R", true, 0.0f );
	entity.Update( 0.25f );
	expectArmFn( getClipFn( "walk", 0.25 ), 0.25 );
	animation.SetAnimationTime( 0.6 );
	expectArmFn( getClipFn( "walk", 0.6 ), 0.25 );

	// Note: The base changes under it, to another clip and to a blend space
	animation.SetAnimation( "run" );
	entity.Update( 0.25f );
	expectArmFn( getClipFn( "run", 0.25 ), 0.5 );
	animation.SetBlendValue( 1.0f );
	animation.SetBlendSpace( BlendSpace{ { { "walk", 1.0f } } } );
	entity.Update( 0.25f );
	const SkeletonPose space = GetPlayerPose( animation.GetCrossfade(), m_Source.animationLib, data );
	expectArmFn( space, 0.75 );
	EXPECT_NE( GetInspectorText( animation ).find( "A layer plays wave from the bone UpperArm.R" ), std::string::npos );

	// Note: Without the layer only the base is seen
	animation.StopLayer( 0.5f );
	EXPECT_FALSE( animation.GetLayer().IsPlaying() );
	EXPECT_EQ( GetInspectorText( animation ).find( "A layer" ), std::string::npos );
	entity.Update( 0.25f );
	entity.Update( 0.25f );
	const SkeletonPose alone = GetPlayerPose( animation.GetCrossfade(), m_Source.animationLib, data );
	for( u32 bone = 0; bone < data.GetBoneCount(); ++bone )
	{
		EXPECT_EQ( entity.GetSkeleton()->GetPose().bones[bone].rotation, alone.bones[bone].rotation ) << data.bones[bone].name;
	}

	// Note: The level is saved the same with a layer and without
	Json::Value before;
	Json::Value after;
	ASSERT_TRUE( entity.SerializeComponents( before ) );
	animation.PlayLayer( "wave", "UpperArm.R", true, 0.0f );
	ASSERT_TRUE( entity.SerializeComponents( after ) );
	EXPECT_EQ( before, after );
	EXPECT_TRUE( animation.GetLayer().IsPlaying() );

	// Note: A ragdoll hides it like the clip, though it goes on
	PhysicsComponent& component = *entity.AddComponent<PhysicsComponent>();
	component.SetBodyType( BodyType::Dynamic );
	component.Editor_SetCompound( "humanoid" );
	RunSteps( 5 );
	ExpectBonesOnBodies( component, 1e-3f );
	EXPECT_TRUE( animation.GetLayer().IsPlaying() );
}

TEST_F( MultiBodyTests, SettingTheTimeOfAnAnimationShowsThatMoment )
{
	Entity& entity = *m_Level.CreateEntity( "Animated" );
	entity.AddComponent<BonesComponent>()->SetModel( &m_Model );
	AnimationComponent& animation = *entity.AddComponent<AnimationComponent>();

	animation.SetClips( "humanoid" );

	// Note: Without a clip there is no time to set
	animation.SetAnimationTime( 0.5 );
	EXPECT_EQ( animation.GetAnimationTime(), 0.0 );

	animation.SetAnimation( "walk" );
	const AnimationClip& walk   = *m_Source.animationLib.FindClip( "walk" );
	const double         length = walk.GetLength();
	struct Case
	{
		double seconds;
		double inLoop;
		double once;
	};
	const Case cases[] = {
	    { 0.3, 0.3, 0.3 },
	    { 0.0, 0.0, 0.0 },
	    { length + 0.2, 0.2, length },
	    { length * 3.0 + 0.2, 0.2, length },
	    { -0.2, length - 0.2, 0.0 },
	};
	for( const Case& each : cases )
	{
		for( const bool bLoop : { true, false } )
		{
			// Note: Nothing updates the level, as when it is paused
			animation.SetLoopAnimation( bLoop );
			animation.SetAnimationTime( each.seconds );
			const double expected = bLoop ? each.inLoop : each.once;
			EXPECT_NEAR( animation.GetAnimationTime(), expected, 1e-9 ) << each.seconds << " loop " << bLoop;

			const SkeletonPose pose = GetClipPose( walk, animation.GetAnimationTime(), m_Source.skeleton );
			for( u64 bone = 0; bone < pose.bones.size(); ++bone )
			{
				EXPECT_EQ( entity.GetSkeleton()->GetPose().bones[bone].rotation, pose.bones[bone].rotation ) << each.seconds << " bone " << bone;
			}
		}
	}

	// Note: It plays on from there
	animation.SetAnimationTime( 0.5 );
	animation.SetAnimationSpeed( 2.0f );
	m_Level.Update( 0.1f );
	EXPECT_NEAR( animation.GetAnimationTime(), 0.7, 1e-6 );
}

TEST_F( MultiBodyTests, AnAnimationFadesToTheNextOne )
{
	Entity&             entity    = *m_Level.CreateEntity( "Animated" );
	BonesComponent&     bones     = *entity.AddComponent<BonesComponent>();
	AnimationComponent& animation = *entity.AddComponent<AnimationComponent>();
	animation.SetClips( MakeClips( { MakeHoldClip( "first", Vec3::V_Zero ), MakeHoldClip( "second", Vec3( 4.0f, 0.0f, 0.0f ) ) } ) );

	// Note: Without a model there is nothing to fade
	for( int i = 0; i < 10; ++i )
	{
		animation.SetAnimation( i % 2 == 0 ? "second" : "first", 1.0f );
	}
	EXPECT_EQ( animation.GetCrossfade().GetClipCount(), 1u );

	bones.SetModel( &m_Model );
	const auto getPlaceFn = [&entity]() { return entity.GetSkeleton()->GetPose().bones[0].position.x; };
	m_Level.Update( 0.25f );
	EXPECT_FLOAT_EQ( getPlaceFn(), 0.0f );

	// Note: As in a level saved before there were fades, it jumps
	animation.SetAnimation( "second" );
	m_Level.Update( 0.25f );
	EXPECT_FLOAT_EQ( getPlaceFn(), 4.0f );

	animation.SetFadeSeconds( 0.5f );
	animation.SetAnimation( "first" );
	m_Level.Update( 0.25f );
	EXPECT_FLOAT_EQ( getPlaceFn(), 2.0f );

	// Note: The seconds of the call go before the ones of the component
	animation.SetAnimation( "second", 0.0f );
	m_Level.Update( 0.25f );
	EXPECT_FLOAT_EQ( getPlaceFn(), 4.0f );

	animation.SetAnimation( "first" );
	m_Level.Update( 0.125f );
	animation.SetAnimationTime( 0.0 );
	EXPECT_FLOAT_EQ( getPlaceFn(), 0.0f );
}

TEST_F( MultiBodyTests, AnAnimationFadesToABlendSpaceAndBack )
{
	const BlendSpace space{ { { "still", 0.0f, 1.0f, false }, { "fast", 2.0f, 1.0f, false } }, 0.0f };
	Entity&          entity = *m_Level.CreateEntity( "Animated" );
	entity.AddComponent<BonesComponent>()->SetModel( &m_Model );
	AnimationComponent& animation  = *entity.AddComponent<AnimationComponent>();
	const auto          getPlaceFn = [&entity]() { return entity.GetSkeleton()->GetPose().bones[0].position.x; };
	animation.SetClips( MakeClips( { MakeHoldClip( "still", Vec3::V_Zero ), MakeHoldClip( "fast", Vec3( 4.0f, 0.0f, 0.0f ) ), MakeHoldClip( "wave", Vec3( 8.0f, 0.0f, 0.0f ) ) } ) );
	animation.SetAnimation( "wave" );
	m_Level.Update( 0.1f );
	EXPECT_FLOAT_EQ( getPlaceFn(), 8.0f );

	// Note: The value was set before the space
	animation.SetBlendValue( 1.0f );
	animation.SetBlendSpace( space, 0.5f );
	m_Level.Update( 0.25f );
	EXPECT_FLOAT_EQ( getPlaceFn(), ( 8.0f + 2.0f ) * 0.5f );
	m_Level.Update( 0.25f );
	EXPECT_FLOAT_EQ( getPlaceFn(), 2.0f );
	animation.SetBlendValue( 2.0f );
	m_Level.Update( 0.1f );
	EXPECT_FLOAT_EQ( getPlaceFn(), 4.0f );

	// Note: The same clip as before the space, and then the space again at the value set meanwhile
	animation.SetFadeSeconds( 0.5f );
	animation.SetAnimation( "wave" );
	m_Level.Update( 0.25f );
	EXPECT_FLOAT_EQ( getPlaceFn(), ( 4.0f + 8.0f ) * 0.5f );
	animation.SetBlendValue( 0.0f );
	m_Level.Update( 0.25f );
	EXPECT_FLOAT_EQ( getPlaceFn(), 8.0f );
	animation.SetBlendSpace( space );
	m_Level.Update( 0.5f );
	EXPECT_FLOAT_EQ( getPlaceFn(), 0.0f );
}

// Animations that play the humanoid's state machine, which the session finds by its name
class StateMachineComponentTests : public MultiBodyTests
{
protected:
	void SetUp() override
	{
		MultiBodyTests::SetUp();
		m_Entity = m_Level.CreateEntity( "Animated" );
		m_Entity->AddComponent<BonesComponent>()->SetModel( &m_Model );
		m_Animation = m_Entity->AddComponent<AnimationComponent>().get();
		m_Animation->SetClips( "humanoid" );
	}

	SkeletonPose GetClipPoseAt( const char* clip, double seconds ) const
	{
		return GetClipPose( *m_Source.animationLib.FindClip( clip ), seconds, m_Source.skeleton );
	}

	void ExpectPose( const SkeletonPose& expected ) const
	{
		const SkeletonPose& pose = m_Entity->GetSkeleton()->GetPose();
		ASSERT_EQ( pose.bones.size(), expected.bones.size() );
		for( u64 i = 0; i < pose.bones.size(); ++i )
		{
			EXPECT_LT( pose.bones[i].position.Distance( expected.bones[i].position ), 1e-4f ) << i;
			EXPECT_GT( fabsf( pose.bones[i].rotation.Dot( expected.bones[i].rotation ) ), 1.0f - 1e-5f ) << i;
		}
	}

	std::string GetState() const { return m_Animation->GetStatePlayer().GetState()->name; }

	Entity*             m_Entity    = nullptr;
	AnimationComponent* m_Animation = nullptr;
};

TEST_F( StateMachineComponentTests, ItPlaysInsteadOfTheClip )
{
	m_Animation->SetAnimation( "wave" );
	m_Level.Update( 0.5f );
	ExpectPose( GetClipPoseAt( "wave", 0.5 ) );
	EXPECT_FALSE( m_Animation->SetTrigger( "jump" ) );
	EXPECT_EQ( m_Animation->GetStatePlayer().GetState(), nullptr );

	m_Animation->SetStateMachine( "humanoid" );
	m_Level.Update( 0.25f );
	EXPECT_EQ( GetState(), "stand" );
	ExpectPose( GetClipPoseAt( "idle", 0.25 ) );

	// Note: There is no time to set
	m_Animation->SetAnimationTime( 1.0 );
	ExpectPose( GetClipPoseAt( "idle", 0.25 ) );

	EXPECT_TRUE( m_Animation->SetParameter( "speed", 1.4f ) );
	EXPECT_FALSE( m_Animation->SetParameter( "sped", 1.4f ) );
	m_Level.Update( 0.5f );
	EXPECT_EQ( GetState(), "move" );

	// Note: The middle of the fade, which takes 0.15 seconds, was at the first mark
	const AnimationClip& walk = *m_Source.animationLib.FindClip( "walk" );
	ExpectPose( GetClipPoseAt( "walk", static_cast<double>( walk.marks[0].time ) / static_cast<double>( AnimationClip::kTicksPerSecond ) - 0.075 + 0.5 ) );
	EXPECT_TRUE( m_Animation->SetTrigger( "jump" ) );
	m_Level.Update( 0.1f );
	EXPECT_EQ( GetState(), "jump" );
	ExpectPose( GetClipPoseAt( "jump", 0.1 ) );

	m_Animation->SetStateMachine( "" );
	m_Level.Update( 0.25f );
	ExpectPose( GetClipPoseAt( "wave", 0.75 ) );
}

TEST_F( StateMachineComponentTests, ALayerGoesOverIt )
{
	m_Animation->SetStateMachine( "humanoid" );
	m_Animation->PlayLayer( "wave", "UpperArm.R", true, 0.0f );
	m_Level.Update( 0.5f );
	SkeletonPose       expected = GetClipPoseAt( "idle", 0.5 );
	const SkeletonPose wave     = GetClipPoseAt( "wave", 0.5 );
	const u32          arm      = m_Source.skeleton.FindBone( "UpperArm.R" );
	for( u32 bone = arm; bone < m_Source.skeleton.bones[arm].end; ++bone )
	{
		expected.bones[bone] = wave.bones[bone];
	}
	ExpectPose( expected );
}

TEST_F( StateMachineComponentTests, ItIsSavedWithoutItsParameters )
{
	m_Animation->SetStateMachine( "humanoid" );
	m_Animation->SetParameter( "speed", 4.0f );
	m_Level.Update( 0.5f );

	Json::Value json;
	ASSERT_TRUE( m_Entity->SerializeComponents( json ) );
	const Json::Value& data = json[1]["m_Data"];
	EXPECT_EQ( data["m_StateMachine"].asString(), "humanoid" );
	EXPECT_EQ( data["m_Clips"].asString(), "humanoid" );
	EXPECT_EQ( data.size(), 6u );

	// Note: A level saved before there were state machines doesn't have the name
	for( const bool bHasIt : { true, false } )
	{
		const std::string stateMachine = bHasIt ? R"(, "m_StateMachine": "humanoid")" : "";
		ScopedTempDir     directory;
		Level             level( directory.Write( "testStates.lvl", R"({ "m_Entities": [ { "m_Name": "Animated", "m_SerializedComponents": [
			{ "m_TypeName": "AnimationComponent", "m_Data": { "m_Animation": "wave")"
		                                                                + stateMachine + " } } ] } ] }" ) );
		ASSERT_TRUE( level.Load() );
		const AnimStateMachinePlayer& player = level.FindEntity( 1 )->GetComponent<AnimationComponent>()->GetStatePlayer();
		ASSERT_EQ( player.GetState() != nullptr, bHasIt );
		if( bHasIt )
		{
			EXPECT_EQ( player.GetState()->name, "stand" );
			EXPECT_EQ( player.GetParameterValue( 1 ), 0.0f );
		}
	}
}

TEST_F( StateMachineComponentTests, AClipThatTheDictionaryDoesNotHaveGivesOneWarning )
{
	std::vector<AnimationClip> clips = m_Source.animationLib.clips;
	std::erase_if( clips, []( const AnimationClip& clip ) { return clip.name == "idle" || clip.name == "jog"; } );
	m_Animation->SetClips( MakeClips( clips ) );
	m_Animation->SetStateMachine( "humanoid" );

	LogCapture log;
	m_Level.Update( 0.1f );
	m_Level.Update( 0.1f );
	EXPECT_EQ( log.GetOutput(), "warning: AnimationComponent: state move of humanoid plays jog, which testClips doesn't have\n"
	                            "warning: AnimationComponent: state stand of humanoid plays idle, which testClips doesn't have\n" );
	ExpectPose( m_Source.skeleton.GetRestPose() );
}

TEST_F( StateMachineComponentTests, ASpeedOrAMarkThatTheDictionaryDoesNotHaveGivesOneWarning )
{
	std::vector<AnimationClip> clips = m_Source.animationLib.clips;
	for( AnimationClip& clip : clips )
	{
		clip.marks.clear();
		clip.groundSpeed = clip.name == "run" ? 0.0f : clip.groundSpeed;
	}
	m_Animation->SetClips( MakeClips( clips ) );
	m_Animation->SetStateMachine( "humanoid" );

	LogCapture log;
	m_Level.Update( 0.1f );
	m_Level.Update( 0.1f );
	EXPECT_EQ( log.GetOutput(), "warning: AnimationComponent: state move of humanoid looks for the mark feetTogether in walk, which doesn't have it\n"
	                            "warning: AnimationComponent: state move of humanoid looks for the mark feetTogether in jog, which doesn't have it\n"
	                            "warning: AnimationComponent: state move of humanoid leaves out run, which has no ground speed\n" );
}

TEST_F( StateMachineComponentTests, OtherClipsStartItAgain )
{
	m_Animation->SetStateMachine( "humanoid" );
	m_Animation->SetTrigger( "jump" );
	m_Level.Update( 0.1f );
	EXPECT_EQ( GetState(), "jump" );
	m_Animation->SetClips( MakeClips( { MakeHoldClip( "idle", Vec3( 1.0f, 2.0f, 3.0f ) ) } ) );
	EXPECT_EQ( GetState(), "stand" );
	m_Level.Update( 0.1f );
	EXPECT_EQ( m_Entity->GetSkeleton()->GetPose().bones[0].position, Vec3( 1.0f, 2.0f, 3.0f ) );
}

TEST_F( StateMachineComponentTests, TwoCharactersPlayItWithTheirOwnClips )
{
	BonesModel beast;
	beast.m_Definition.skeletonData.bones = { BoneData{ "Spine" } };
	beast.m_Definition.dofData            = DofData( beast.m_Definition.skeletonData );
	beast.m_Definition.skeletonName       = "testBeast";
	ClipDictionaryData data;
	data.skeleton                      = "testBeast";
	data.bones                         = { "Spine" };
	data.library.clips                 = { MakeHoldClip( "idle", Vec3::V_Zero ), MakeHoldClip( "walk", Vec3( 4.0f, 0.0f, 0.0f ) ) };
	data.library.clips[1].stop         = AnimationClip::kTicksPerSecond;
	data.library.clips[1].groundSpeed  = 6.0f;
	const shared<ClipDictionary> clips = new_shared<ClipDictionary>( "testBeast.clips", ResourceState::New );
	clips->Build( data );

	Entity& entity = *m_Level.CreateEntity( "Beast" );
	entity.AddComponent<BonesComponent>()->SetModel( &beast );
	AnimationComponent& animation = *entity.AddComponent<AnimationComponent>();
	animation.SetClips( clips );
	for( AnimationComponent* each : { m_Animation, &animation } )
	{
		each->SetStateMachine( "humanoid" );
		each->SetParameter( "speed", each == &animation ? 6.0f : 1.4f );
	}
	for( int i = 0; i < 60; ++i )
	{
		m_Level.Update( 1.0f / 60.0f );
	}
	EXPECT_EQ( GetState(), "move" );
	EXPECT_EQ( animation.GetStatePlayer().GetState()->name, "move" );
	EXPECT_FLOAT_EQ( m_Animation->GetStatePlayer().GetGroundSpeed(), 1.4f );
	EXPECT_FLOAT_EQ( animation.GetStatePlayer().GetGroundSpeed(), 6.0f );
	EXPECT_FLOAT_EQ( entity.GetSkeleton()->GetPose().bones[0].position.x, 4.0f );
}

TEST_F( StateMachineComponentTests, OneThatDoesNotExistGivesAnErrorAndTheClipPlays )
{
	m_Animation->SetAnimation( "wave" );
	LogCapture log;
	m_Animation->SetStateMachine( "missing" );
	EXPECT_TRUE( log.Contains( "error: AnimationComponent: failed to load the state machine missing" ) );
	m_Level.Update( 0.5f );
	ExpectPose( GetClipPoseAt( "wave", 0.5 ) );
}

TEST_F( StateMachineComponentTests, TheInspectorShowsItsStateAndParameters )
{
	EXPECT_EQ( GetInspectorText( *m_Animation ).find( "speed" ), std::string::npos );
	m_Animation->SetStateMachine( "humanoid" );
	const std::string text = GetInspectorText( *m_Animation );
	for( const char* shown : { "Clips", "State machine", "humanoid", "It is in the state stand", "speed", "bGrounded", "jump" } )
	{
		EXPECT_NE( text.find( shown ), std::string::npos ) << shown << " in " << text;
	}

	// Note: The clip isn't used meanwhile
	EXPECT_EQ( text.find( "Loop" ), std::string::npos );
}

TEST_F( MultiBodyTests, ModelsWithTheSameSkeletonShareItsClips )
{
	// Note: Taller, and with a bone of its own above the head
	ModelSource tall = m_Source;
	for( BoneData& bone : tall.skeleton.bones )
	{
		bone.defaultTransform.position *= Scalar( 1.5f );
	}
	const u32 neck                                      = tall.AddBone( "Neck", tall.FindBone( "Chest" ), ScaledTransform( Vec3( 0.0f, 0.1f, 0.0f ), Quat::V_Identity, Vec3::V_One ), true );
	tall.skeleton.bones[tall.FindBone( "Head" )].parent = neck;
	tall.SortBones();
	SkeletonHierarchy hierarchy;
	ASSERT_TRUE( SkeletonAsset::ReadFile( kHumanoidSkeleton, hierarchy ) );
	BonesModel    model;
	ModelDrawData drawData;
	tall.Build( model.m_Definition, drawData );
	ASSERT_EQ( model.m_Definition.LinkSkeleton( hierarchy ), "" );

	Entity& entity = *m_Level.CreateEntity( "Tall" );
	entity.AddComponent<BonesComponent>()->SetModel( &model );
	AnimationComponent& animation = *entity.AddComponent<AnimationComponent>();
	animation.SetClips( "humanoid" );
	for( const AnimationClip& clip : m_Source.animationLib.clips )
	{
		SCOPED_TRACE( clip.name );
		animation.SetAnimation( clip.name );
		animation.SetAnimationTime( 0.3 );
		const SkeletonPose  expected = GetClipPose( clip, animation.GetAnimationTime(), m_Source.skeleton );
		const SkeletonPose& pose     = entity.GetSkeleton()->GetPose();
		for( u32 bone = 0; bone < m_Source.GetBoneCount(); ++bone )
		{
			EXPECT_EQ( pose.bones[tall.FindBone( m_Source.skeleton.bones[bone].name )].rotation, expected.bones[bone].rotation ) << bone;
		}
		EXPECT_EQ( pose.bones[tall.FindBone( "Neck" )].position, Vec3( 0.0f, 0.1f, 0.0f ) );
	}
}

TEST_F( MultiBodyTests, ClipsOfAnotherSkeletonDoNotMoveTheModel )
{
	ClipDictionaryData data;
	data.skeleton                      = "testBeast";
	data.library.clips                 = { MakeHoldClip( "hold", Vec3( 1.0f, 2.0f, 3.0f ) ) };
	const shared<ClipDictionary> clips = new_shared<ClipDictionary>( "testBeast.clips", ResourceState::New );
	clips->Build( data );
	Entity& entity = *m_Level.CreateEntity( "Animated" );
	entity.AddComponent<BonesComponent>()->SetModel( &m_Model );
	AnimationComponent& animation = *entity.AddComponent<AnimationComponent>();
	animation.SetAnimation( "hold" );

	LogCapture log;
	RunSteps( 2 );
	EXPECT_EQ( log.GetOutput(), "warning: AnimationComponent: it has no clips for the model , so it stays at rest\n" );
	EXPECT_NE( GetInspectorText( animation ).find( "Choose its clips" ), std::string::npos );

	animation.SetClips( clips );
	RunSteps( 2 );
	EXPECT_TRUE( log.Contains( "warning: AnimationComponent: testBeast is for the skeleton testBeast, but the model  has humanoid, so it stays at rest\n" ) ) << log.GetOutput();
	EXPECT_EQ( entity.GetSkeleton()->GetPose().bones[0].position, m_Source.skeleton.bones[0].defaultTransform.position );
	EXPECT_NE( GetInspectorText( animation ).find( "for another skeleton" ), std::string::npos );

	animation.SetClips( "missing" );
	EXPECT_TRUE( log.Contains( "error: AnimationComponent: failed to load the clips missing" ) );
}

TEST_F( MultiBodyTests, AModelThatIsNotUpToDateWithItsSkeletonGivesAnError )
{
	const auto linkFn = []( BonesModel& model ) {
		model.m_Skeleton.SetName( model.m_Definition.skeletonName );
		App::GetSession().GetResourceManager().Resolve( model.m_Skeleton );
		LogCapture log;
		EXPECT_TRUE( model.LinkInternal() );
		return log.GetOutput();
	};
	EXPECT_EQ( linkFn( m_Model ), "" );
	m_Model.m_Definition.skeletonData.bones[m_Source.FindBone( "Toes.R" )].name = "Claw.R";
	EXPECT_EQ( linkFn( m_Model ), "error: Model : it isn't up to date with humanoid.skel, it has no bone Toes.R, so no clips move it. Open it in the Model Editor and export it again\n" );
	m_Model.m_Definition.skeletonName = "missing";
	EXPECT_EQ( linkFn( m_Model ), "error: Model : its skeleton missing is not available, so no clips move it\n" );
}

TEST_F( MultiBodyTests, SwappingTheModelStartsItsNewBonesAtRest )
{
	BonesModel other;
	other.m_Definition                                                 = m_Model.m_Definition;
	other.m_Definition.skeletonData.bones[0].defaultTransform.position = Vec3( 0.0f, 7.0f, 0.0f );
	other.m_Definition.dofData                                         = DofData( other.m_Definition.skeletonData );
	const shared<ClipDictionary> clips                                 = MakeClips( { MakeHoldClip( "first", Vec3( 1.0f, 2.0f, 3.0f ) ), MakeHoldClip( "second", Vec3( 4.0f, 5.0f, 6.0f ) ) } );

	// Note: The skeleton belongs to the animation in one case, and to the actor in the other
	for( const bool bActor : { false, true } )
	{
		Entity&             entity    = *m_Level.CreateEntity( "Animated" );
		BonesComponent&     bones     = *entity.AddComponent<BonesComponent>();
		AnimationComponent& animation = *entity.AddComponent<AnimationComponent>();
		if( bActor )
		{
			entity.AddComponent<PhysicsComponent>()->Editor_SetCapsule( 0.3f, 1.8f );
		}
		bones.SetModel( &m_Model );
		animation.SetClips( clips );
		animation.SetAnimation( "first" );
		RunSteps( 1 );
		const Skeleton* skeleton = entity.GetSkeleton();
		ASSERT_NE( skeleton, nullptr );
		EXPECT_EQ( skeleton->GetPose().bones[0].position, Vec3( 1.0f, 2.0f, 3.0f ) );

		// Note: Setting the same model again doesn't change the skeleton
		bones.SetModel( &m_Model );
		EXPECT_EQ( skeleton->GetPose().bones[0].position, Vec3( 1.0f, 2.0f, 3.0f ) );

		// Note: The model changes between the update of the animation and the physics, to one with the same number of bones
		entity.Update( GetWorld().GetStepTime() );
		bones.SetModel( &other );
		GetWorld().Update( GetWorld().GetStepTime() );
		EXPECT_EQ( entity.GetSkeleton(), skeleton );
		EXPECT_EQ( skeleton->GetData(), &other.m_Definition.skeletonData );
		EXPECT_EQ( skeleton->GetPose().bones[0].position, Vec3( 0.0f, 7.0f, 0.0f ) );

		// Note: The clips aren't of the model, so they go on in the new one
		RunSteps( 2 );
		EXPECT_EQ( skeleton->GetPose().bones[0].position, Vec3( 1.0f, 2.0f, 3.0f ) );
		animation.SetAnimation( "second" );
		RunSteps( 1 );
		EXPECT_EQ( skeleton->GetPose().bones[0].position, Vec3( 4.0f, 5.0f, 6.0f ) );
		bones.SetModel( &m_Model );
		RunSteps( 1 );
		EXPECT_EQ( skeleton->GetPose().bones[0].position, Vec3( 4.0f, 5.0f, 6.0f ) );
	}
}

TEST_F( MultiBodyTests, APoseIsLostWithTheBonesItWasFor )
{
	BonesModel          still;
	Entity&             entity    = *m_Level.CreateEntity( "Animated" );
	BonesComponent&     bones     = *entity.AddComponent<BonesComponent>();
	AnimationComponent& animation = *entity.AddComponent<AnimationComponent>();
	animation.SetClips( MakeClips( { MakeHoldClip( "hold", Vec3( 1.0f, 2.0f, 3.0f ) ) } ) );
	animation.SetAnimation( "hold" );
	entity.AddComponent<PhysicsComponent>()->Editor_SetCapsule( 0.3f, 1.8f );
	bones.SetModel( &m_Model );
	entity.Update( GetWorld().GetStepTime() );

	// Note: A model without bones, and then the first model again
	bones.SetModel( &still );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
	GetWorld().Update( GetWorld().GetStepTime() );
	bones.SetModel( &m_Model );
	GetWorld().Update( GetWorld().GetStepTime() );
	ASSERT_NE( entity.GetSkeleton(), nullptr );
	EXPECT_EQ( entity.GetSkeleton()->GetPose().bones[0].position, m_Source.skeleton.bones[0].defaultTransform.position );
}

TEST_F( MultiBodyTests, EntitiesWithAModelShareItsBonesEachInItsPose )
{
	const Skeleton* skeletons[2] = {};
	for( int i = 0; i < 2; ++i )
	{
		Entity& entity = *m_Level.CreateEntity( "Animated" );
		entity.AddComponent<BonesComponent>()->SetModel( &m_Model );
		AnimationComponent& animation = *entity.AddComponent<AnimationComponent>();
		animation.SetClips( MakeClips( { MakeHoldClip( "hold", Vec3( 1.0f, 2.0f, 3.0f ) ) } ) );
		animation.SetAnimation( i == 0 ? "hold" : "" );
		skeletons[i] = entity.GetSkeleton();
		ASSERT_NE( skeletons[i], nullptr );
	}
	RunSteps( 1 );
	EXPECT_EQ( skeletons[0]->GetData(), skeletons[1]->GetData() );
	EXPECT_EQ( skeletons[0]->GetPose().bones[0].position, Vec3( 1.0f, 2.0f, 3.0f ) );
	EXPECT_EQ( skeletons[1]->GetPose().bones[0].position, m_Source.skeleton.bones[0].defaultTransform.position );
}

TEST_F( MultiBodyTests, AMeshHasTheTrianglesOfTheModelNextToIt )
{
	BonesModel low;
	BonesModel high;
	low.m_Definition.triangles.SetMesh( { Vec3( -1.0f, 0.0f, -1.0f ), Vec3( -1.0f, 0.0f, 1.0f ), Vec3( 1.0f, 0.0f, 0.0f ) }, { 0, 1, 2 } );
	high.m_Definition.triangles.SetMesh( { Vec3( -1.0f, 2.0f, -1.0f ), Vec3( -1.0f, 2.0f, 1.0f ), Vec3( 1.0f, 2.0f, 0.0f ) }, { 0, 1, 2 } );

	// Note: Added before there is a model, as a level can have its components in any order
	Entity&           entity    = *m_Level.CreateEntity( "Floor" );
	PhysicsComponent& component = *entity.AddComponent<PhysicsComponent>();
	component.Editor_SetMesh();
	auto getBoundsFn = [&component]() { return GetActor( component ).GetCollider().GetBounds(); };
	EXPECT_TRUE( GetActor( component ).GetCollider().IsEmpty() );

	BonesComponent& bones = *entity.AddComponent<BonesComponent>();
	bones.SetModel( &low );
	EXPECT_FLOAT_EQ( getBoundsFn().max.y, 0.0f );
	bones.SetModel( &high );
	EXPECT_FLOAT_EQ( getBoundsFn().max.y, 2.0f );
	entity.SetScale( Vec3( 1.0f, 3.0f, 1.0f ) );
	EXPECT_FLOAT_EQ( getBoundsFn().max.y, 6.0f );

	// Note: Other shapes don't depend on the model
	component.Editor_SetSphere( 0.5f );
	const Collider* sphere = &GetActor( component ).GetCollider();
	bones.SetModel( &low );
	EXPECT_EQ( &GetActor( component ).GetCollider(), sphere );
	component.Editor_SetMesh();
	EXPECT_FLOAT_EQ( getBoundsFn().max.y, 0.0f );
	ASSERT_TRUE( entity.RemoveComponent<BonesComponent>() );
	EXPECT_TRUE( GetActor( component ).GetCollider().IsEmpty() );
	RunSteps( 2 );
}

TEST_F( MultiBodyTests, AnEntityHasASkeletonOnlyWhileSomethingMovesIt )
{
	PhysicsComponent& component = AddRagdoll( ScaledTransform() );
	Entity&           entity    = *component.GetOwner();
	const Skeleton*   skeleton  = entity.GetSkeleton();
	ASSERT_NE( skeleton, nullptr );

	// Note: Without the animation, the bodies still need the skeleton
	entity.AddComponent<AnimationComponent>();
	EXPECT_EQ( entity.GetSkeleton(), skeleton );
	ASSERT_TRUE( entity.RemoveComponent<AnimationComponent>() );
	EXPECT_EQ( entity.GetSkeleton(), skeleton );

	// Note: A single body doesn't need the skeleton, only the animation does
	component.Editor_SetCapsule( 0.3f, 1.8f );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
	entity.AddComponent<AnimationComponent>();
	EXPECT_NE( entity.GetSkeleton(), nullptr );
	RunSteps( 2 );
	ASSERT_TRUE( entity.RemoveComponent<AnimationComponent>() );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );

	component.Editor_SetCompound( "humanoid" );
	EXPECT_NE( entity.GetSkeleton(), nullptr );
	ASSERT_TRUE( entity.RemoveComponent<BonesComponent>() );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
	RunSteps( 2 );
	entity.AddComponent<BonesComponent>()->SetModel( &m_Model );
	EXPECT_NE( entity.GetSkeleton(), nullptr );
	ASSERT_TRUE( entity.RemoveComponent<PhysicsComponent>() );
	EXPECT_EQ( entity.GetSkeleton(), nullptr );
	RunSteps( 2 );
}

// Two boxes without a joint between them, from a .collider made for these tests
class TwoBoxesTests : public testing::Test
{
protected:
	void SetUp() override
	{
		for( const bool bOverlapping : { false, true } )
		{
			ColliderData data;
			for( int i = 0; i < 2; ++i )
			{
				ColliderShape shape;
				shape.type          = ColliderType::Box;
				shape.pose.position = Vec3( static_cast<float>( i ) * ( bOverlapping ? 0.5f : 2.0f ), 0.0f, 0.0f );
				data.bodies.emplace_back().shapes.push_back( shape );
			}
			ASSERT_TRUE( ColliderAsset::Editor_WriteFile( m_Directory.PathTo( bOverlapping ? "colliders/testOver.collider" : "colliders/testApart.collider" ), data ) );
		}
		ASSERT_TRUE( App::GetSession().Init( "", "", m_Directory.GetPath() ) );
		m_Level.GetPhysicsWorld().SetGravity( Vec3::V_Zero );
	}
	void TearDown() override
	{
		m_Level.ClearEntities();
		App::GetSession().Shutdown();
	}

	PhysicsComponent& Add( const char* colliderName )
	{
		Entity*           entity  = m_Level.CreateEntity( colliderName );
		PhysicsComponent& physics = *entity->AddComponent<PhysicsComponent>();
		physics.SetBodyType( BodyType::Dynamic );
		physics.Editor_SetCompound( colliderName );
		return physics;
	}

	void RunSteps( int steps )
	{
		for( int i = 0; i < steps; ++i )
		{
			m_Level.Update( m_Level.GetPhysicsWorld().GetStepTime() );
		}
	}

	ScopedTempDir m_Directory;
	Level         m_Level;
};

TEST_F( TwoBoxesTests, ThoseThatOverlapAtRestNeverPushEachOther )
{
	PhysicsComponent& component = Add( "testOver" );
	RunSteps( 30 );
	EXPECT_TRUE( m_Level.GetPhysicsWorld().GetPairs().empty() );
	EXPECT_TRUE( GetActor( component ).GetBodyPose( 1 ) == GetActor( component ).GetBodyPose( 0 ) );

	// Note: Makes the bodies again, now apart from each other
	component.Editor_SetCompound( "testApart" );
	GetActor( component ).SetBodyLinearVelocity( 1, Vec3( -3.0f, 0.0f, 0.0f ) );
	RunSteps( 60 );
	EXPECT_LT( GetActor( component ).GetBodyLinearVelocity( 0 ).x, -1.0f );
	EXPECT_GT( GetActor( component ).GetBodyCentroid( 1 ).x - GetActor( component ).GetBodyCentroid( 0 ).x, 0.95f );
}

TEST_F( TwoBoxesTests, AContactIsInTheSpaceOfTheBodyThatTouches )
{
	PhysicsActor& actor = GetActor( Add( "testApart" ) );

	// Note: The box is at 2, 0, 0 of the body, so it goes to 2, 1, 0 of the world
	actor.SetBodyPose( 1, RigidTransform( Vec3( 2.0f, -1.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) );
	PhysicsActor& wall = AddActor( m_Level.GetPhysicsWorld(), new_unique<BoxCollider>( Vec3( 0.5f, 0.5f, 0.5f ) ), RigidTransform( Vec3( 2.99f, 1.0f, 0.0f ), Quat::V_Identity ), BodyType::Static );
	RunSteps( 1 );

	// Note: The normal is to the right in the world, which is down for the turned box
	ASSERT_EQ( m_Level.GetPhysicsWorld().GetContacts().size(), 1u );
	const Contact& contact = m_Level.GetPhysicsWorld().GetContacts()[0];
	ASSERT_EQ( contact.first, &actor.GetBody( 1 ) );
	EXPECT_TRUE( IsClose( contact.manifold.normal, Vec3( 0.0f, -1.0f, 0.0f ), 1e-4f ) );
	ASSERT_EQ( contact.manifold.pointCount, 4u );
	for( u32 i = 0; i < contact.manifold.pointCount; ++i )
	{
		EXPECT_NEAR( contact.manifold.points[i].position.y, -0.495f, 1e-4f );
		EXPECT_NEAR( fabsf( contact.manifold.points[i].position.x - 2.0f ), 0.5f, 1e-4f );
		EXPECT_NEAR( fabsf( contact.manifold.points[i].position.z ), 0.5f, 1e-4f );
	}
	m_Level.GetPhysicsWorld().DestroyActor( &wall );
}

TEST_F( TwoBoxesTests, AJointFromOutsideStaysWithTheFirstBody )
{
	PhysicsComponent& component = Add( "testApart" );
	GetActor( component ).AddJoint( MakeJointAt<SpringJoint>( nullptr, &GetActor( component ), Vec3( 0.0f, 2.0f, 0.0f ), Vec3::V_Zero ) );
	component.GetOwner()->SetScale( Vec3( 2.0f, 2.0f, 2.0f ) );
	EXPECT_EQ( GetActor( component ).GetJointCount(), 1u );
	EXPECT_EQ( GetActor( component ).GetBodyCount(), 2u );
	EXPECT_TRUE( IsClose( GetActor( component ).GetBodyCentroid( 1 ), Vec3( 4.0f, 0.0f, 0.0f ), 1e-5f ) );
}
