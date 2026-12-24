#include "physicsWorld.h"

#include <core/editor/debugDraw.h>
#include <core/math/geometry/intersection.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/physics/collider/collider.h>
#include <core/physics/contacts/contacts.h>
#include <core/physics/physicsActor.h>
#include <core/physics/physicsEntity.h>
#include <core/physics/rigidBody.h>
#include <core/physics/solver/lastImpulses.h>
#include <core/system/log.h>
#include <core/utils/containers.h>

#include <algorithm>
#include <chrono>
#include <utility>

namespace
{
bool IsDynamic( const PhysicsActor& actor )
{
	return actor.GetBodyType() == BodyType::Dynamic;
}

// Note: Whether the solver moves this body. Sleeping bodies are only in contacts with other sleeping ones
bool IsMoved( const RigidBody* body )
{
	return body != nullptr && body->GetType() == BodyType::Dynamic && !body->IsAsleep();
}

// Note: For two bodies that touch or are joined, when the solver moves at least one
u32 GetIsland( const RigidBody* first, const RigidBody* second )
{
	return IsMoved( first ) ? first->GetIslandIndex() : second->GetIslandIndex();
}

bool CanMove( const PhysicsActor& actor )
{
	return actor.GetBodyType() != BodyType::Static && !actor.IsAsleep();
}

// Note: flags are those of a collider or of one of its shapes
bool IsFound( const Collider& collider, const QueryFilter& filter )
{
	const CollisionFlags& flags = collider.GetCollisionFlags();
	return ( flags.types & filter.types ) != 0 && ( flags.resolve != 0 || ( filter.bDetectors && flags.detect != 0 ) );
}

void SendCollisionStarted( const PhysicsActor& actor, PhysicsActor& other )
{
	if( actor.GetEntity() != nullptr )
	{
		actor.GetEntity()->OnCollisionStarted( other );
	}
}

void SendCollisionEnded( const PhysicsActor& actor, PhysicsActor& other )
{
	if( actor.GetEntity() != nullptr )
	{
		actor.GetEntity()->OnCollisionEnded( other );
	}
}

void AddIgnoredPair( const Joint& joint, const PhysicsActor& first, const PhysicsActor& second, std::vector<BodyPair>& outIgnored )
{
	if( joint.DoBodiesCollide() || joint.GetFirst() == nullptr || joint.GetSecond() == nullptr )
		return;

	const PhysicsActor* firstJoined  = joint.GetFirst()->GetActor();
	const PhysicsActor* secondJoined = joint.GetSecond()->GetActor();
	if( ( firstJoined == &first && secondJoined == &second ) || ( firstJoined == &second && secondJoined == &first ) )
	{
		outIgnored.push_back( { joint.GetFirst(), joint.GetSecond() } );
	}
}

// Note: The pairs of bodies that never collide, between two actors or inside one. A joint always belongs to one of the actors it joins
std::vector<BodyPair> FindIgnoredPairs( const PhysicsActor& first, const PhysicsActor& second )
{
	std::vector<BodyPair> ignored;
	for( const PhysicsActor* actor : { &first, &second } )
	{
		for( u32 i = 0; i < actor->GetJointCount(); ++i )
		{
			AddIgnoredPair( actor->GetJoint( i ), first, second, ignored );
		}
		for( const ActorChild& child : actor->GetChildren() )
		{
			AddIgnoredPair( *child.joint, first, second, ignored );
		}
	}
	if( &first == &second )
	{
		ignored.insert( ignored.end(), first.GetIgnoredPairs().begin(), first.GetIgnoredPairs().end() );
	}
	return ignored;
}

bool IsIgnored( const RigidBody& first, const RigidBody& second, const std::vector<BodyPair>& ignored )
{
	for( const BodyPair& pair : ignored )
	{
		if( ( pair.first == &first && pair.second == &second ) || ( pair.first == &second && pair.second == &first ) )
			return true;
	}
	return false;
}

// Note: Keeps only the pairs of shapes with that response. Inside one actor, each pair of bodies is compared once
ShapePairFn MakeShapePairFn( const PhysicsActor& first, const PhysicsActor& second, CollisionResponse response, const std::vector<BodyPair>& ignored )
{
	return [&first, &second, response, ignored]( u32 firstShape, u32 secondShape ) {
		const RigidBody&      firstBody   = first.GetBodyOfShape( firstShape );
		const RigidBody&      secondBody  = second.GetBodyOfShape( secondShape );
		const CollisionFlags& firstFlags  = first.GetCollider().GetShape( firstShape ).GetCollisionFlags();
		const CollisionFlags& secondFlags = second.GetCollider().GetShape( secondShape ).GetCollisionFlags();
		const bool            bRepeated   = &first == &second && firstBody.GetIndex() >= secondBody.GetIndex();

		ShapePair pair;
		pair.bCompared = !bRepeated && firstFlags.GetResponse( secondFlags ) == response && !IsIgnored( firstBody, secondBody, ignored );
		pair.reach     = response == CollisionResponse::Resolve ? firstBody.GetReach() + secondBody.GetReach() : 0.0f;
		pair.group     = firstBody.GetIndex() * second.GetBodyCount() + secondBody.GetIndex();
		return pair;
	};
}

bool HasShapes( const PhysicsActor& first, const PhysicsActor& second, const ShapePairFn& pairFn )
{
	for( u32 i = 0; i < first.GetShapeCount(); ++i )
	{
		for( u32 j = 0; j < second.GetShapeCount(); ++j )
		{
			if( pairFn( i, j ).bCompared )
				return true;
		}
	}
	return false;
}

void DrawIsland( const Island& island )
{
	BoundingBox bounds;
	for( const RigidBody* body : island.bodies )
	{
		const PhysicsActor& actor = *body->GetActor();
		if( body->GetIndex() == 0 && actor.HasCollider() )
		{
			bounds.Add( actor.GetCollider().GetBounds().Transformed( actor.GetBodyPose( 0 ) ) );
		}
	}
	if( !bounds.IsEmpty() )
	{
		debugDraw::DrawAxisAlignedBox( AxisAlignedBox( bounds ), island.bodies.front()->IsAsleep() ? Color::V_Gray : Color::V_Yellow );
	}
}

void DrawTree( const DynamicBvh& tree, const Color& color )
{
	constexpr float kParentAlpha = 0.3f;
	if( tree.GetRoot() == Bvh::kNoNode )
		return;

	std::vector<u32> stack = { tree.GetRoot() };
	while( !stack.empty() )
	{
		const u32 node = stack.back();
		stack.pop_back();
		const bool bLeaf = tree.IsLeaf( node );
		debugDraw::DrawAxisAlignedBox( AxisAlignedBox( tree.GetNodeBounds( node ) ), bLeaf ? color : color.WithAlpha( kParentAlpha ) );
		if( !bLeaf )
		{
			stack.push_back( tree.GetChild( node, 0 ) );
			stack.push_back( tree.GetChild( node, 1 ) );
		}
	}
}
} // namespace

PhysicsWorld::PhysicsWorld()  = default;
PhysicsWorld::~PhysicsWorld() = default;

PhysicsActor* PhysicsWorld::CreateActor()
{
	GAIA_ASSERT( !m_bUpdating );
	m_Actors.push_back( unique<PhysicsActor>( new PhysicsActor( *this ) ) );
	PhysicsActor* actor = m_Actors.back().get();
	if( m_FreeHandles.empty() )
	{
		actor->m_Handle = static_cast<u32>( m_Leaves.size() );
		m_Leaves.emplace_back();
	}
	else
	{
		actor->m_Handle = m_FreeHandles.back();
		m_FreeHandles.pop_back();
	}
	m_Leaves[actor->m_Handle].actor = actor;
	return actor;
}

// Note: Keeps the order of the others, so the same level always gives the same result
void PhysicsWorld::DestroyActor( PhysicsActor* actor )
{
	GAIA_ASSERT( !m_bUpdating );
	actor->LeaveWorld();
	m_Leaves[actor->m_Handle] = ActorLeaf();
	m_FreeHandles.push_back( actor->m_Handle );
	std::erase_if( m_Actors, [actor]( const unique<PhysicsActor>& other ) { return other.get() == actor; } );
}

std::vector<RigidBody*> PhysicsWorld::GetBodies() const
{
	std::vector<RigidBody*> bodies;
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		for( u32 i = 0; i < actor->GetBodyCount(); ++i )
		{
			bodies.push_back( &actor->GetMutableBody( i ) );
		}
	}
	return bodies;
}

std::vector<Joint*> PhysicsWorld::GetJoints() const
{
	std::vector<Joint*> joints;
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		for( u32 i = 0; i < actor->GetJointCount(); ++i )
		{
			joints.push_back( &actor->GetJoint( i ) );
		}
		for( const ActorChild& child : actor->GetChildren() )
		{
			joints.push_back( child.joint.get() );
		}
	}
	return joints;
}

void PhysicsWorld::RemoveCollider( PhysicsActor& actor )
{
	ActorLeaf& leaf = m_Leaves[actor.m_Handle];
	if( leaf.node == kNoNode )
		return;

	RemoveContacts( actor );
	GetTree( leaf.bMoving ).Remove( leaf.node );
	leaf.node = kNoNode;

	std::vector<PhysicsActor*> ended;
	for( const ActorPair& pair : m_DetectedPairs )
	{
		if( pair.first == &actor || pair.second == &actor )
		{
			ended.push_back( pair.first == &actor ? pair.second : pair.first );
		}
	}

	auto isActorsFn = [&actor]( const ActorPair& pair ) { return pair.first == &actor || pair.second == &actor; };
	std::erase_if( m_Pairs, isActorsFn );
	std::erase_if( m_DetectedPairs, isActorsFn );

	// Note: Told at the end, as the entities can change the lists
	for( PhysicsActor* other : ended )
	{
		SendCollisionEnded( *other, actor );
	}
}

void PhysicsWorld::RemoveContacts( PhysicsActor& actor )
{
	WakeTouching( actor );
	std::erase_if( m_Contacts, [&actor]( const Contact& contact ) { return contact.first->GetActor() == &actor || contact.second->GetActor() == &actor; } );
}

void PhysicsWorld::RemoveBody( RigidBody& body )
{
	WakeTouching( body );
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		actor->RemoveJointsOf( body );
	}
	for( Island& island : m_Islands )
	{
		std::erase( island.bodies, &body );
	}
	std::erase_if( m_Islands, []( const Island& island ) { return island.bodies.empty(); } );
	std::erase_if( m_Contacts, [&body]( const Contact& contact ) { return contact.first == &body || contact.second == &body; } );
}

void PhysicsWorld::UpdateColliderAndWake( PhysicsActor& actor )
{
	// Note: Wakes what is near where it was and near where it is now
	WakeTouching( actor );
	UpdateColliderFromBodies( actor );
	WakeAround( actor );
}

void PhysicsWorld::WakeAround( PhysicsActor& actor )
{
	// Note: Waking a body also wakes what touches it
	if( actor.GetBodyType() != BodyType::Static )
	{
		actor.WakeUp();
		return;
	}

	WakeTouching( actor );
	if( !actor.HasCollider() || actor.GetCollider().IsEmpty() )
		return;

	// Note: Sleeping actors are all in the static tree
	for( const u32 handle : GetStaticTree().Query( AxisAlignedBox( m_Leaves[actor.m_Handle].bounds ) ) )
	{
		m_Leaves[handle].actor->WakeUp();
	}
}

void PhysicsWorld::WakeAll()
{
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		actor->WakeUp();
	}
}

void PhysicsWorld::WakeTouching( const PhysicsActor& actor )
{
	for( const Contact& contact : m_Contacts )
	{
		if( contact.first->GetActor() == &actor || contact.second->GetActor() == &actor )
		{
			contact.first->GetActor()->WakeUp();
			contact.second->GetActor()->WakeUp();
		}
	}
	for( const ActorPair& pair : m_DetectedPairs )
	{
		if( pair.first == &actor || pair.second == &actor )
		{
			pair.first->WakeUp();
			pair.second->WakeUp();
		}
	}
}

void PhysicsWorld::WakeTouching( const RigidBody& body )
{
	for( const Contact& contact : m_Contacts )
	{
		if( contact.first == &body || contact.second == &body )
		{
			contact.first->GetActor()->WakeUp();
			contact.second->GetActor()->WakeUp();
		}
	}
}

void PhysicsWorld::SetCanSleep( bool bCanSleep )
{
	if( bCanSleep != m_bCanSleep )
	{
		m_bCanSleep = bCanSleep;
		WakeAll();
	}
}

void PhysicsWorld::SetGravity( const Vec3& gravity )
{
	if( gravity != m_Gravity )
	{
		m_Gravity = gravity;
		WakeAll();
	}
}

void PhysicsWorld::SetStepRate( u32 stepsPerSecond )
{
	GAIA_ASSERT( stepsPerSecond > 0 );
	m_Time.stepTime = 1.0f / static_cast<float>( stepsPerSecond );
}

void PhysicsWorld::Update( float deltaTime )
{
	m_bUpdating                          = true;
	const std::vector<RigidBody*> bodies = GetBodies();
	m_Time.Advance( deltaTime );
	for( RigidBody* body : bodies )
	{
		body->GatherForces( deltaTime );
	}

	if( m_Time.HasStep() )
	{
		TakeSteps( bodies );
	}

	// Note: All the actors are placed first, so an entity that looks at another one finds it in its place
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		actor->InterpolatePoses( m_Time.GetStepFraction() );
	}
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		actor->UpdateEntityPose();
		actor->UpdateSkeletonPose();
	}
	m_bUpdating = false;
}

void PhysicsWorld::TakeSteps( const std::vector<RigidBody*>& bodies )
{
	const auto              start = std::chrono::steady_clock::now();
	std::vector<RigidBody*> moving;
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		actor->StartSimulating();

		// Note: Static ones too, as they could have been moving before
		actor->StartStep();
	}
	for( RigidBody* body : bodies )
	{
		body->AverageForces( m_Time.gatheredTime );
		if( body->GetType() != BodyType::Static )
		{
			moving.push_back( body );
		}
	}

	u32 steps = 0;
	while( m_Time.TakeStep() )
	{
		Step( moving );
		++steps;
	}

	// Note: Queries use them until the next step
	UpdateCollidersFromBodies();

	for( RigidBody* body : bodies )
	{
		body->ClearForces();
	}
	m_Editor_StepCost = std::chrono::duration<float, std::milli>( std::chrono::steady_clock::now() - start ).count() / static_cast<float>( steps );
}

void PhysicsWorld::Reset()
{
	GAIA_ASSERT( m_Actors.empty() );
	m_Leaves.clear();
	m_FreeHandles.clear();
	m_MovingTree.Clear();
	m_StaticTree.Clear();
	m_Time.Reset();
}

u64 PhysicsWorld::Editor_GetAsleepCount() const
{
	u64 count = 0;
	for( const RigidBody* body : GetBodies() )
	{
		count += body->IsAsleep() ? 1 : 0;
	}
	return count;
}

void PhysicsWorld::Editor_DebugDraw( const PhysicsDrawSettings& settings ) const
{
	if( settings.bTrees )
	{
		DrawTree( m_StaticTree, Color::V_Gray );
		DrawTree( m_MovingTree, Color::V_Cyan );
	}
	if( settings.bColliders )
	{
		for( const unique<PhysicsActor>& actor : m_Actors )
		{
			actor->Editor_DebugDraw();
		}
	}
	if( settings.bContacts )
	{
		for( const Contact& contact : m_Contacts )
		{
			contact.manifold.Transformed( contact.first->GetActor()->GetInterpolatedBodyPose( contact.first->GetIndex() ) ).Editor_DebugDraw();
		}
	}
	if( settings.bIslands )
	{
		for( const Island& island : m_Islands )
		{
			DrawIsland( island );
		}
	}
	if( settings.bJoints )
	{
		for( const Joint* joint : GetJoints() )
		{
			joint->Editor_DebugDraw();
		}
	}
}

void PhysicsWorld::PhysicsTime::Advance( float deltaTime )
{
	// Note: In longer frames the game slows down, as the extra steps would make the next frame even longer
	constexpr float kMaxFrameTime = 0.05f;

	pendingTime += Min( deltaTime, kMaxFrameTime );
	gatheredTime += deltaTime;
}

bool PhysicsWorld::PhysicsTime::TakeStep()
{
	if( !HasStep() )
		return false;

	pendingTime -= stepTime;
	gatheredTime = 0.0f;
	return true;
}

void PhysicsWorld::PhysicsTime::Reset()
{
	pendingTime  = 0.0f;
	gatheredTime = 0.0f;
}

void PhysicsWorld::Step( const std::vector<RigidBody*>& bodies )
{
	// Note: Done before finding the contacts too, or a body that lost its support could stay asleep
	FindIslands( bodies );
	UpdateCollidersFromBodies();
	FindPairs();
	FindContacts();
	UpdateDetections();
	FindIslands( bodies );
	if( m_bCanSleep )
	{
		SleepAtRest( bodies );
	}
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		if( actor->GetBodyType() != BodyType::Static )
		{
			actor->StartStep();
		}
	}
	SolveIslands();
	for( RigidBody* body : bodies )
	{
		body->UpdateStillTime( m_Time.stepTime );
	}
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		actor->ShareStillTime();
	}
}

void PhysicsWorld::UpdateCollidersFromBodies()
{
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		// Note: An actor that just stopped still has to move to the static tree. The ones that can't move are updated by what changes them
		if( CanMove( *actor ) || m_Leaves[actor->m_Handle].bMoving )
		{
			UpdateColliderFromBodies( *actor );
		}
	}
}

void PhysicsWorld::UpdateColliderFromBodies( PhysicsActor& actor )
{
	if( !actor.HasCollider() )
		return;

	actor.UpdateColliderPosesFromBodies();
	for( u32 i = 0; i < actor.GetBodyCount(); ++i )
	{
		actor.GetMutableBody( i ).UpdateReach( m_Gravity, m_Time.stepTime );
	}

	// Note: Actors change tree when they change type or sleep
	ActorLeaf& leaf    = m_Leaves[actor.m_Handle];
	const bool bMoving = CanMove( actor );
	leaf.bounds        = actor.GetReachedBounds( ContactManifold::kMargin * 0.5f );
	if( leaf.node != kNoNode && leaf.bMoving == bMoving )
	{
		const Vec3 nextMove = bMoving ? actor.GetBodyLinearVelocity( 0 ) * Scalar( m_Time.stepTime ) : Vec3::V_Zero;
		GetTree( bMoving ).Move( leaf.node, leaf.bounds, nextMove );
		return;
	}

	if( leaf.node != kNoNode )
	{
		GetTree( leaf.bMoving ).Remove( leaf.node );
	}
	leaf.bMoving = bMoving;
	leaf.node    = GetTree( bMoving ).Add( leaf.bounds, actor.m_Handle );
}

void PhysicsWorld::FindPairs()
{
	m_DetectCandidates.clear();

	// Note: Pairs of sleeping actors are kept, as the trees don't find them
	std::erase_if( m_Pairs, [this]( const ActorPair& pair ) { return !AreAsleep( *pair.first, *pair.second ); } );
	std::vector<std::pair<u32, u32>>       nearPairs   = GetMovingTree().GetPairs();
	const std::vector<std::pair<u32, u32>> staticPairs = GetMovingTree().GetPairs( GetStaticTree() );
	nearPairs.insert( nearPairs.end(), staticPairs.begin(), staticPairs.end() );
	for( const auto& [firstHandle, secondHandle] : nearPairs )
	{
		// Note: The order of a pair is always the same, as the normal and the features of its contacts depend on it
		const ActorLeaf& firstLeaf  = m_Leaves[Min( firstHandle, secondHandle )];
		const ActorLeaf& secondLeaf = m_Leaves[Max( firstHandle, secondHandle )];
		PhysicsActor&    first      = *firstLeaf.actor;
		PhysicsActor&    second     = *secondLeaf.actor;

		// Note: The trees use boxes with some margin, so the exact boxes are compared too
		const CollisionResponse response = first.GetCollider().GetCollisionFlags().GetResponse( second.GetCollider().GetCollisionFlags() );
		if( response == CollisionResponse::Ignore || !Intersects( AxisAlignedBox( firstLeaf.bounds ), AxisAlignedBox( secondLeaf.bounds ) ) )
			continue;

		// Note: Compounds can resolve with some shapes and detect with others
		if( HasShapes( first, second, MakeShapePairFn( first, second, CollisionResponse::Detect, {} ) ) )
		{
			m_DetectCandidates.push_back( { &first, &second } );
		}
		if( !IsDynamic( first ) && !IsDynamic( second ) )
			continue;

		if( HasShapes( first, second, MakeShapePairFn( first, second, CollisionResponse::Resolve, FindIgnoredPairs( first, second ) ) ) )
		{
			m_Pairs.push_back( { &first, &second } );
		}
	}
}

void PhysicsWorld::FindContacts()
{
	// Note: Contacts between sleeping bodies go first and don't change, so they still have their impulses when they wake
	auto                       isAsleep   = [this]( const Contact& contact ) { return AreAsleep( *contact.first->GetActor(), *contact.second->GetActor() ); };
	const auto                 firstAwake = std::stable_partition( m_Contacts.begin(), m_Contacts.end(), isAsleep );
	const std::vector<Contact> lastContacts( firstAwake, m_Contacts.end() );
	const LastImpulses         lastImpulses( lastContacts );
	m_Contacts.erase( firstAwake, m_Contacts.end() );

	for( const ActorPair& pair : m_Pairs )
	{
		if( !AreAsleep( *pair.first, *pair.second ) )
		{
			AddActorContacts( *pair.first, *pair.second, lastImpulses );
		}
	}
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		if( actor->GetBodyCount() > 1 && actor->SelfCollides() && IsDynamic( *actor ) && !AreAsleep( *actor, *actor ) )
		{
			AddActorContacts( *actor, *actor, lastImpulses );
		}
	}
}

void PhysicsWorld::AddActorContacts( PhysicsActor& first, PhysicsActor& second, const LastImpulses& lastImpulses )
{
	std::vector<ContactManifold> manifolds;
	const ShapePairFn            pairFn = MakeShapePairFn( first, second, CollisionResponse::Resolve, FindIgnoredPairs( first, second ) );
	const Vec3                   origin = first.GetPose().position;
	AddContacts( first.GetCollider(), first.GetBodyPoseFrom( 0, origin ), second.GetCollider(), second.GetBodyPoseFrom( 0, origin ), manifolds, ContactManifold::kMargin, pairFn );

	// Note: The contacts of the same two bodies are next to each other
	u64 firstContact = m_Contacts.size();
	for( const ContactManifold& manifold : manifolds )
	{
		const ContactFeature& feature    = manifold.points[0].feature;
		RigidBody&            firstBody  = first.GetMutableBody( first.GetBodyOfShape( feature.firstShape ).GetIndex() );
		RigidBody&            secondBody = second.GetMutableBody( second.GetBodyOfShape( feature.secondShape ).GetIndex() );
		if( firstContact < m_Contacts.size() && ( m_Contacts.back().first != &firstBody || m_Contacts.back().second != &secondBody ) )
		{
			lastImpulses.Restore( m_Contacts, firstContact );
			firstContact = m_Contacts.size();
		}

		// Note: The collider's space is the first body's
		Contact& contact = m_Contacts.emplace_back( Contact{ &firstBody, &secondBody, manifold } );
		if( firstBody.GetIndex() > 0 )
		{
			contact.manifold = manifold.Transformed( UnTransform( firstBody.GetLocalPose(), first.GetLocalPose() ) );
		}
	}
	lastImpulses.Restore( m_Contacts, firstContact );
}

void PhysicsWorld::FindIslands( const std::vector<RigidBody*>& bodies )
{
	IslandFinder finder( bodies );
	for( const Contact& contact : m_Contacts )
	{
		finder.Join( contact.first, contact.second );
	}
	for( const Joint* joint : GetJoints() )
	{
		finder.Join( joint->GetFirst(), joint->GetSecond() );
	}
	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		for( u32 i = 1; i < actor->GetBodyCount(); ++i )
		{
			finder.Join( &actor->GetBody(), &actor->GetBody( i ) );
		}
	}
	m_Islands = finder.GetIslands();
	for( u32 i = 0; i < m_Islands.size(); ++i )
	{
		for( RigidBody* body : m_Islands[i].bodies )
		{
			body->m_IslandIndex = i;
			body->m_StillTime   = m_Islands[i].stillTime;
			body->m_bAsleep     = body->m_bAsleep && body->IsAtRest();
		}
	}
}

void PhysicsWorld::SleepAtRest( const std::vector<RigidBody*>& bodies )
{
	for( RigidBody* body : bodies )
	{
		if( body->IsAtRest() )
		{
			body->FallAsleep();
		}
	}
}

void PhysicsWorld::SolveIslands()
{
	std::vector<std::vector<Contact*>> contactsOfIslands( m_Islands.size() );
	std::vector<std::vector<Joint*>>   jointsOfIslands( m_Islands.size() );
	for( Contact& contact : m_Contacts )
	{
		if( IsMoved( contact.first ) || IsMoved( contact.second ) )
		{
			contactsOfIslands[GetIsland( contact.first, contact.second )].push_back( &contact );
		}
	}
	for( Joint* joint : GetJoints() )
	{
		if( IsMoved( joint->GetFirst() ) || IsMoved( joint->GetSecond() ) )
		{
			jointsOfIslands[GetIsland( joint->GetFirst(), joint->GetSecond() )].push_back( joint );
		}
	}

	for( u32 i = 0; i < m_Islands.size(); ++i )
	{
		if( !m_Islands[i].bodies.front()->IsAsleep() )
		{
			m_Solver.Step( m_Islands[i].bodies, contactsOfIslands[i], jointsOfIslands[i], m_Gravity, m_Time.stepTime );
		}
	}

	for( const unique<PhysicsActor>& actor : m_Actors )
	{
		if( actor->GetBodyType() == BodyType::Kinematic && !actor->IsAsleep() )
		{
			std::vector<RigidBody*> bodies;
			for( u32 i = 0; i < actor->GetBodyCount(); ++i )
			{
				bodies.push_back( &actor->GetMutableBody( i ) );
			}
			m_Solver.Step( bodies, {}, {}, m_Gravity, m_Time.stepTime );
		}
	}
}

bool PhysicsWorld::AreAsleep( const PhysicsActor& first, const PhysicsActor& second ) const
{
	const bool bAnyAsleep = first.IsAsleep() || second.IsAsleep();
	return bAnyAsleep && !m_Leaves[first.m_Handle].bMoving && !m_Leaves[second.m_Handle].bMoving;
}

void PhysicsWorld::UpdateDetections()
{
	std::vector<ActorPair> touching;
	for( const ActorPair& pair : m_DetectedPairs )
	{
		if( AreAsleep( *pair.first, *pair.second ) )
		{
			touching.push_back( pair );
		}
	}
	for( const ActorPair& pair : m_DetectCandidates )
	{
		const Vec3 origin = pair.first->GetPose().position;
		if( AreTouching( pair.first->GetCollider(), pair.first->GetBodyPoseFrom( 0, origin ), pair.second->GetCollider(), pair.second->GetBodyPoseFrom( 0, origin ), MakeShapePairFn( *pair.first, *pair.second, CollisionResponse::Detect, {} ) ) )
		{
			touching.push_back( pair );
		}
	}

	// Note: Sorted, as the trees give them in any order
	auto isBeforeFn = []( const ActorPair& a, const ActorPair& b ) {
		if( a.first->m_Handle != b.first->m_Handle )
			return a.first->m_Handle < b.first->m_Handle;

		return a.second->m_Handle < b.second->m_Handle;
	};
	std::sort( touching.begin(), touching.end(), isBeforeFn );

	std::vector<ActorPair> ended;
	std::vector<ActorPair> started;
	for( const ActorPair& pair : m_DetectedPairs )
	{
		if( !std::binary_search( touching.begin(), touching.end(), pair, isBeforeFn ) )
		{
			ended.push_back( pair );
		}
	}
	for( const ActorPair& pair : touching )
	{
		if( !std::binary_search( m_DetectedPairs.begin(), m_DetectedPairs.end(), pair, isBeforeFn ) )
		{
			started.push_back( pair );
		}
	}
	m_DetectedPairs = std::move( touching );

	for( const ActorPair& pair : ended )
	{
		SendCollisionEnded( *pair.first, *pair.second );
		SendCollisionEnded( *pair.second, *pair.first );
	}
	for( const ActorPair& pair : started )
	{
		SendCollisionStarted( *pair.first, *pair.second );
		SendCollisionStarted( *pair.second, *pair.first );
	}
}

bool PhysicsWorld::Raycast( const Ray& ray, float maxDistance, QueryHit& outHit, const QueryFilter& filter ) const
{
	// Note: Moved to start at the origin, so it is as exact far away
	const Ray nearRay( Vec3::V_Zero, ray.direction );

	auto testActorFn = [&]( u32 handle, float& distance ) {
		PhysicsActor&   actor    = *m_Leaves[handle].actor;
		const Collider& collider = actor.GetCollider();
		if( &actor == filter.ignored || !IsFound( collider, filter ) )
			return false;

		bool bHit = false;
		for( u32 i = 0; i < collider.GetShapeCount(); ++i )
		{
			const Collider& shape = collider.GetShape( i );
			RayHit          hit;
			if( IsFound( shape, filter ) && RaycastTransformed( shape, collider.FindShapePose( actor.GetBodyPoseFrom( 0, ray.origin ), i ), nearRay, distance, hit ) )
			{
				bHit     = true;
				distance = hit.distance;
				hit.point += ray.origin;
				outHit = QueryHit{ hit, &actor, i };
			}
		}
		return bHit;
	};
	const bool bMoving = GetMovingTree().Raycast( ray, maxDistance, testActorFn );
	return GetStaticTree().Raycast( ray, bMoving ? outHit.distance : maxDistance, testActorFn ) || bMoving;
}

std::vector<PhysicsActor*> PhysicsWorld::Overlap( const Collider& collider, const RigidTransform& pose, const QueryFilter& filter ) const
{
	const AxisAlignedBox   bounds( collider.GetBounds().Transformed( pose ) );
	std::vector<u32>       handles       = GetMovingTree().Query( bounds );
	const std::vector<u32> staticHandles = GetStaticTree().Query( bounds );
	handles.insert( handles.end(), staticHandles.begin(), staticHandles.end() );

	std::vector<PhysicsActor*> touching;
	for( const u32 handle : handles )
	{
		PhysicsActor*   actor     = m_Leaves[handle].actor;
		const Collider& other     = actor->GetCollider();
		auto            isFoundFn = [&other, &filter]( u32 first, u32 second ) { return ShapePair{ IsFound( other.GetShape( second ), filter ) }; };
		if( actor != filter.ignored && IsFound( other, filter ) && AreTouching( collider, RigidTransform( Vec3::V_Zero, pose.rotation ), other, actor->GetBodyPoseFrom( 0, pose.position ), isFoundFn ) )
		{
			touching.push_back( actor );
		}
	}

	std::sort( touching.begin(), touching.end(), []( const PhysicsActor* a, const PhysicsActor* b ) { return a->m_Handle < b->m_Handle; } );
	return touching;
}
