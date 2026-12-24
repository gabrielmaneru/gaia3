#include "physicsActor.h"

#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/scaledTransform.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/compoundCollider.h>
#include <core/physics/colliderData.h>
#include <core/physics/contacts/contacts.h>
#include <core/physics/physicsEntity.h>
#include <core/physics/physicsWorld.h>
#include <core/physics/solver/solverBody.h>
#include <core/system/log.h>
#include <core/utils/containers.h>

namespace
{
const Color& GetDebugColor( const CollisionFlags& flags, const RigidBody& body )
{
	if( flags.resolve == 0 )
		return Color::V_Orange;

	if( body.GetType() == BodyType::Static )
		return Color::V_SkyBlue;

	if( body.GetType() == BodyType::Kinematic )
		return Color::V_Pink;

	return body.IsAsleep() ? Color::V_Teal : Color::V_LightGreen;
}
} // namespace

PhysicsActor::PhysicsActor( PhysicsWorld& world )
    : m_World( world )
{
	m_Bodies.push_back( new_unique<RigidBody>( *this, 0 ) );
	m_MassProperties.emplace_back();
}

void PhysicsActor::LeaveWorld()
{
	SetCollider( nullptr );
	for( const unique<RigidBody>& body : m_Bodies )
	{
		m_World.RemoveBody( *body );
	}
}

void PhysicsActor::SetCollider( unique<Collider> collider, const std::vector<u32>& bodies )
{
	GAIA_ASSERT( !m_World.m_bUpdating );

	u32 count = 1;
	for( const u32 body : bodies )
	{
		count = Max( count, body + 1 );
	}
	GAIA_ASSERT( count == 1 || ( collider != nullptr && collider->GetType() == ColliderType::Compound ) );
	GAIA_ASSERT( bodies.empty() || ( collider != nullptr && bodies.size() == collider->GetShapeCount() ) );

	if( collider == nullptr )
	{
		m_World.RemoveCollider( *this );
	}
	else
	{
		m_World.RemoveContacts( *this );
	}
	m_Collider = std::move( collider );
	UpdateBodies( count );
	AssignShapes( bodies );
	m_World.UpdateColliderAndWake( *this );
	UpdateMass();
}

void PhysicsActor::UpdateBodies( u32 count )
{
	RemoveJointsBetweenBodies();
	for( u32 i = 1; i < GetBodyCount(); ++i )
	{
		m_World.WakeTouching( GetBody( i ) );
		if( i >= count )
		{
			m_World.RemoveBody( GetMutableBody( i ) );
		}
	}
	m_Bodies.resize( Min( GetBodyCount(), count ) );
	while( GetBodyCount() < count )
	{
		m_Bodies.push_back( new_unique<RigidBody>( *this, GetBodyCount() ) );
	}

	for( u32 i = 1; i < count; ++i )
	{
		GetMutableBody( i ).StartAs( GetBody() );
	}
	WakeUp();
	m_IgnoredPairs.clear();
	m_bBodiesMoved = true;
}

void PhysicsActor::AssignShapes( const std::vector<u32>& bodies )
{
	m_Shapes.clear();
	m_MassProperties.assign( GetBodyCount(), MassProperties() );
	if( !HasCollider() )
		return;

	std::vector<std::vector<u32>> shapesOfBodies( GetBodyCount() );
	std::vector<BoundingBox>      boundsOfBodies( GetBodyCount() );
	for( u32 i = 0; i < GetCollider().GetShapeCount(); ++i )
	{
		const Collider& shape = GetCollider().GetShape( i );
		const u32       body  = bodies.empty() ? 0 : bodies[i];
		m_Shapes.push_back( { body, GetCollider().GetShapePose( i ) } );
		shapesOfBodies[body].push_back( i );
		if( !shape.IsEmpty() )
		{
			boundsOfBodies[body].Add( shape.GetBounds().Transformed( GetShapePose( i ) ) );
		}
	}

	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		GetMutableBody( i ).m_Radius = boundsOfBodies[i].IsEmpty() ? 0.0f : boundsOfBodies[i].GetSize().Length() * 0.5f;
	}
	if( GetBodyCount() == 1 )
	{
		m_MassProperties[0] = GetCollider().GetMassProperties();
		return;
	}

	const CompoundCollider& compound = static_cast<const CompoundCollider&>( GetCollider() );
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		m_MassProperties[i] = compound.GetMassProperties( shapesOfBodies[i] );
	}
}

void PhysicsActor::SetFriction( float friction )
{
	if( HasCollider() && friction != GetCollider().GetFriction() )
	{
		m_Collider->SetFriction( friction );
		WakeAround();
	}
}

void PhysicsActor::SetRestitution( float restitution )
{
	if( HasCollider() && restitution != GetCollider().GetRestitution() )
	{
		m_Collider->SetRestitution( restitution );
		WakeAround();
	}
}

void PhysicsActor::SetRollingFriction( float friction )
{
	if( HasCollider() && friction != GetCollider().GetRollingFriction() )
	{
		m_Collider->SetRollingFriction( friction );
		WakeAround();
	}
}

void PhysicsActor::SetCollisionFlags( const CollisionFlags& flags )
{
	for( u32 i = 0; i < GetShapeCount(); ++i )
	{
		SetShapeFlags( i, flags );
	}
}

void PhysicsActor::SetShapeFlags( u32 shape, const CollisionFlags& flags )
{
	if( GetCollider().GetShape( shape ).GetCollisionFlags() != flags )
	{
		m_Collider->SetShapeFlags( shape, flags );
		WakeAround();
	}
}

void PhysicsActor::KeepJoint( unique<Joint> joint )
{
	GAIA_ASSERT( HasBody( joint->GetFirst() ) || HasBody( joint->GetSecond() ) );
	joint->WakeBodies();
	m_Joints.push_back( std::move( joint ) );
}

void PhysicsActor::RemoveJoint( Joint& joint )
{
	joint.WakeBodies();
	std::erase_if( m_Joints, [&joint]( const unique<Joint>& other ) { return other.get() == &joint; } );
}

void PhysicsActor::RemoveJointsBetweenBodies()
{
	for( u32 i = GetJointCount(); i > 0; --i )
	{
		Joint& joint = GetJoint( i - 1 );
		if( HasBody( joint.GetFirst() ) && HasBody( joint.GetSecond() ) )
		{
			RemoveJoint( joint );
		}
	}
}

void PhysicsActor::RemoveJointsOf( const RigidBody& body )
{
	for( u32 i = GetJointCount(); i > 0; --i )
	{
		Joint& joint = GetJoint( i - 1 );
		if( joint.GetFirst() == &body || joint.GetSecond() == &body )
		{
			RemoveJoint( joint );
		}
	}
	for( u64 i = m_Children.size(); i > 0; --i )
	{
		const ActorChild& child = m_Children[i - 1];
		if( child.joint->GetFirst() == &body || child.joint->GetSecond() == &body )
		{
			RemoveChild( *child.actor );
		}
	}
}

void PhysicsActor::MoveJointsToWorld( const RigidTransform& previous )
{
	for( const unique<Joint>& joint : m_Joints )
	{
		if( joint->GetFirst() == nullptr )
		{
			joint->SetFirstFrame( m_InterpolatedPose * UnTransform( previous, joint->GetFirstFrame() ) );
		}
		if( joint->GetSecond() == nullptr )
		{
			joint->SetSecondFrame( m_InterpolatedPose * UnTransform( previous, joint->GetSecondFrame() ) );
		}
	}
}

bool PhysicsActor::CanAddChild( const PhysicsActor& child ) const
{
	if( child.m_Parent != nullptr )
		return false;

	for( const PhysicsActor* actor = this; actor != nullptr; actor = actor->m_Parent )
	{
		if( actor == &child )
			return false;
	}
	return true;
}

void PhysicsActor::KeepChild( PhysicsActor& child, unique<Joint> joint )
{
	const bool bCanAdd = CanAddChild( child );
	GAIA_ASSERT( bCanAdd );
	GAIA_ASSERT( HasBody( joint->GetFirst() ) && child.HasBody( joint->GetSecond() ) );
	if( !bCanAdd )
	{
		KeepJoint( std::move( joint ) );
		return;
	}

	joint->WakeBodies();
	m_Children.push_back( { &child, std::move( joint ) } );
	child.m_Parent = this;
}

void PhysicsActor::RemoveChild( PhysicsActor& child )
{
	GAIA_ASSERT( child.m_Parent == this );
	if( child.m_Parent != this )
		return;

	child.GetParentJoint()->WakeBodies();
	child.m_Parent = nullptr;
	std::erase_if( m_Children, [&child]( const ActorChild& other ) { return other.actor == &child; } );
}

Joint* PhysicsActor::GetParentJoint() const
{
	if( m_Parent == nullptr )
		return nullptr;

	for( const ActorChild& child : m_Parent->m_Children )
	{
		if( child.actor == this )
			return child.joint.get();
	}
	return nullptr;
}

bool PhysicsActor::HasBody( const RigidBody* body ) const
{
	for( const unique<RigidBody>& own : m_Bodies )
	{
		if( own.get() == body )
			return true;
	}
	return false;
}

void PhysicsActor::IgnoreOverlaps()
{
	if( !HasCollider() )
		return;

	auto pairFn = [this]( u32 first, u32 second ) {
		const u32 firstBody  = GetBodyOfShape( first ).GetIndex();
		const u32 secondBody = GetBodyOfShape( second ).GetIndex();
		return ShapePair{ firstBody < secondBody, 0.0f, firstBody * GetBodyCount() + secondBody };
	};
	std::vector<ContactManifold> manifolds;
	AddContacts( GetCollider(), RigidTransform::V_Identity, GetCollider(), RigidTransform::V_Identity, manifolds, 0.0f, pairFn );
	for( const ContactManifold& manifold : manifolds )
	{
		const ContactFeature& feature = manifold.points[0].feature;
		m_IgnoredPairs.push_back( { &GetBodyOfShape( feature.firstShape ), &GetBodyOfShape( feature.secondShape ) } );
	}
	WakeAround();
}

void PhysicsActor::SetSelfCollides( bool bSelfCollides )
{
	if( bSelfCollides != m_bSelfCollides )
	{
		m_bSelfCollides = bSelfCollides;
		WakeUp();
	}
}

void PhysicsActor::WakeUp()
{
	for( const unique<RigidBody>& body : m_Bodies )
	{
		body->m_StillTime = 0.0f;
		body->m_bAsleep   = false;
	}
}

void PhysicsActor::SetBodyType( BodyType type )
{
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		// Note: Updates the angular velocity, as a Kinematic body can turn around a locked axis
		GetMutableBody( i ).m_Mass.type = type;
		SetBodyAngularVelocity( i, GetBodyAngularVelocity( i ) );
	}
	WakeUp();

	// Note: Static actors and those that can move are in different trees of the world
	m_World.UpdateColliderAndWake( *this );
}

void PhysicsActor::SetLockedRotation( bool bX, bool bY, bool bZ )
{
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		BodyMass& mass = GetMutableBody( i ).m_Mass;
		mass.bLockedX  = bX;
		mass.bLockedY  = bY;
		mass.bLockedZ  = bZ;
		SetBodyAngularVelocity( i, GetBodyAngularVelocity( i ) );
	}
	WakeUp();
}

void PhysicsActor::SetCanSleep( bool bCanSleep )
{
	for( const unique<RigidBody>& body : m_Bodies )
	{
		body->m_bCanSleep = bCanSleep;
	}
	WakeUp();
}

void PhysicsActor::SetMass( float mass )
{
	m_Mass = mass;
	UpdateMass();
}

void PhysicsActor::UpdateMass()
{
	constexpr float kMinMass = 0.001f;

	float volume = 0.0f;
	for( const MassProperties& properties : m_MassProperties )
	{
		volume += properties.volume;
	}
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		const float share = volume > 0.0f ? m_MassProperties[i].volume / volume : 1.0f / static_cast<float>( GetBodyCount() );
		GetMutableBody( i ).SetMassProperties( Max( m_Mass * share, kMinMass ), m_MassProperties[i] );
	}
	WakeUp();
}

BodyMass PhysicsActor::GetWholeMass() const
{
	// Note: With a single body, uses its mass as it is, to avoid rounding
	BodyMass whole = GetBody().m_Mass;
	if( GetBodyCount() == 1 )
	{
		whole.centroid    = GetBody().GetLocalCentroid();
		whole.inertiaAxes = GetLocalPose().rotation * whole.inertiaAxes;
		return whole;
	}

	// Note: The mass is used as the volume, so that heavier bodies count more
	std::vector<MassProperties> properties;
	whole.mass = 0.0f;
	for( const unique<RigidBody>& body : m_Bodies )
	{
		const BodyMass& mass = body->m_Mass;
		properties.push_back( { mass.mass, body->GetLocalCentroid(), body->GetLocalPose().rotation * mass.inertiaAxes, mass.inertia / Scalar( mass.mass ) } );
		whole.mass += mass.mass;
	}
	const MassProperties combined = CombineMassProperties( properties );
	whole.centroid                = combined.centroid;
	whole.inertia                 = combined.inertia * Scalar( whole.mass );
	whole.inertiaAxes             = combined.axes;
	return whole;
}

void PhysicsActor::AddVelocity( const Vec3& linear, const Vec3& angular )
{
	if( linear == Vec3::V_Zero && angular == Vec3::V_Zero )
		return;

	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		SetBodyLinearVelocity( i, GetBodyLinearVelocity( i ) + linear + Cross( angular, GetFromCentroid( GetBody( i ) ) ) );
		if( angular != Vec3::V_Zero )
		{
			SetBodyAngularVelocity( i, GetBodyAngularVelocity( i ) + angular );
		}
	}
}

void PhysicsActor::SetInterpolatedPose( const RigidTransform& pose )
{
	const RigidTransform previous = m_InterpolatedPose;
	const RigidTransform placed( pose.position, NormalizeSafe( pose.rotation ) );
	RigidTransform       moved[2] = { m_Pose, m_PrevPose };
	for( RigidTransform& other : moved )
	{
		// Note: When the two poses are the same, goes exactly to the new one, without rounding
		if( other == previous )
		{
			other = placed;
			continue;
		}

		const Vec3 centroid = GetBody().GetLocalCentroid();
		const Vec3 ahead    = other.position - previous.position + other.rotation.Rotate( centroid ) - previous.rotation.Rotate( centroid );
		other.rotation      = Normalize( other.rotation * previous.rotation.Inverse() * placed.rotation );
		other.position      = placed.position + ( ahead + placed.rotation.Rotate( centroid ) - other.rotation.Rotate( centroid ) );
	}

	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		GetMutableBody( i ).TurnVelocity( GetBodyPose( i ).rotation, ( moved[0] * GetBody( i ).GetLocalPose() ).rotation );
	}
	m_Pose             = moved[0];
	m_PrevPose         = moved[1];
	m_InterpolatedPose = placed;

	// Note: Only when the actor really moves, or setting the same pose many times would add up rounding errors
	if( placed != previous )
	{
		MoveJointsToWorld( previous );
	}
	WakeUp();
	m_World.UpdateColliderAndWake( *this );
}

void PhysicsActor::SetLocalPose( const RigidTransform& pose )
{
	GetMutableBody( 0 ).MoveLocalPose( RigidTransform( pose.position, NormalizeSafe( pose.rotation ) ) );
	WakeUp();
	m_World.UpdateColliderAndWake( *this );
}

Vec3 PhysicsActor::GetCentroid() const
{
	return TransformPoint( m_Pose, GetLocalCentroid() );
}

Vec3 PhysicsActor::GetLinearVelocity() const
{
	if( GetBodyCount() == 1 )
		return GetBodyLinearVelocity( 0 );

	Vec3  momentum = Vec3::V_Zero;
	float mass     = 0.0f;
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		momentum += GetBodyLinearVelocity( i ) * Scalar( GetBody( i ).GetMass() );
		mass += GetBody( i ).GetMass();
	}
	return momentum / Scalar( mass );
}

Vec3 PhysicsActor::GetAngularVelocity() const
{
	return GetBodyAngularVelocity( 0 );
}

void PhysicsActor::SetLinearVelocity( const Vec3& velocity )
{
	if( GetBodyCount() == 1 )
	{
		SetBodyLinearVelocity( 0, velocity );
		return;
	}
	AddVelocity( velocity - GetLinearVelocity(), Vec3::V_Zero );
}

void PhysicsActor::SetAngularVelocity( const Vec3& velocity )
{
	if( GetBodyCount() == 1 )
	{
		SetBodyAngularVelocity( 0, velocity );
		return;
	}
	AddVelocity( Vec3::V_Zero, GetBody().m_Mass.RemoveLocked( velocity ) - GetAngularVelocity() );
}

void PhysicsActor::SetVelocity( const Vec3& linear, const Vec3& angular )
{
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		SetBodyLinearVelocity( i, linear + Cross( angular, GetFromCentroid( GetBody( i ) ) ) );
		SetBodyAngularVelocity( i, angular );
	}
}

void PhysicsActor::SetInitialVelocity( const Vec3& linear, const Vec3& angular )
{
	m_InitialLinearVelocity  = linear;
	m_InitialAngularVelocity = angular;
}

Vec3 PhysicsActor::GetVelocityAt( const Vec3& point ) const
{
	return GetLinearVelocity() + Cross( GetAngularVelocity(), point - GetCentroid() );
}

void PhysicsActor::AddForce( const Vec3& force )
{
	const float mass = GetWholeMass().mass;
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		AddBodyForce( i, force * Scalar( GetBody( i ).GetMass() / mass ) );
	}
}

void PhysicsActor::AddForceAt( const Vec3& force, const Vec3& point )
{
	AddForce( force );
	AddTorque( Cross( point - GetCentroid(), force ) );
}

void PhysicsActor::AddTorque( const Vec3& torque )
{
	if( GetBodyCount() == 1 )
	{
		AddBodyTorque( 0, torque );
		return;
	}

	// Note: The force on each body gives it the acceleration of the whole actor
	const BodyMass whole        = GetWholeMass();
	const Vec3     acceleration = whole.ApplyInverseInertia( m_Pose.rotation * whole.inertiaAxes, torque );
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		const BodyMass& mass = GetBody( i ).m_Mass;
		AddBodyForce( i, Cross( acceleration, GetFromCentroid( GetBody( i ) ) ) * Scalar( mass.mass ) );
		AddBodyTorque( i, mass.ApplyInertia( GetBodyPose( i ).rotation * mass.inertiaAxes, acceleration ) );
	}
}

void PhysicsActor::ApplyImpulse( const Vec3& impulse )
{
	AddVelocity( impulse * Scalar( GetWholeMass().GetInverseMass() ), Vec3::V_Zero );
}

void PhysicsActor::ApplyImpulseAt( const Vec3& impulse, const Vec3& point )
{
	if( GetBodyCount() == 1 )
	{
		ApplyBodyImpulseAt( 0, impulse, point );
		return;
	}

	const BodyMass whole = GetWholeMass();
	const Vec3     turn  = whole.ApplyInverseInertia( m_Pose.rotation * whole.inertiaAxes, Cross( point - GetCentroid(), impulse ) );
	AddVelocity( impulse * Scalar( whole.GetInverseMass() ), turn );
}

RigidTransform PhysicsActor::GetBodyPose( u32 body ) const
{
	return m_Pose * GetBody( body ).m_LocalPose;
}

RigidTransform PhysicsActor::GetInterpolatedBodyPose( u32 body ) const
{
	return m_InterpolatedPose * GetBody( body ).m_InterpolatedLocalPose;
}

Vec3 PhysicsActor::GetBodyCentroid( u32 body ) const
{
	return TransformPoint( m_Pose, GetBody( body ).GetLocalCentroid() );
}

RigidTransform PhysicsActor::GetBodyPoseFrom( u32 body, const Vec3& origin ) const
{
	return RigidTransform( m_Pose.position - origin, m_Pose.rotation ) * GetBody( body ).GetLocalPose();
}

void PhysicsActor::SetBodyPose( u32 body, const RigidTransform& pose )
{
	const RigidTransform placed( pose.position, NormalizeSafe( pose.rotation ) );
	if( body == 0 )
	{
		SetInterpolatedPose( placed * Inverse( GetLocalPose() ) );
		return;
	}

	RigidBody& moved = GetMutableBody( body );
	moved.TurnVelocity( GetBodyPose( body ).rotation, placed.rotation );
	moved.m_LocalPose             = UnTransform( m_InterpolatedPose, placed );
	moved.m_PrevLocalPose         = moved.m_LocalPose;
	moved.m_InterpolatedLocalPose = moved.m_LocalPose;
	m_bBodiesMoved                = true;
	WakeUp();
	m_World.UpdateColliderAndWake( *this );
}

Vec3 PhysicsActor::GetBodyLinearVelocity( u32 body ) const
{
	return GetBodyPose( body ).rotation.Rotate( GetBody( body ).m_LinearVelocity );
}

Vec3 PhysicsActor::GetBodyAngularVelocity( u32 body ) const
{
	// Note: Removes what rounding adds around the locked axes
	return GetBody( body ).m_Mass.RemoveLocked( GetBodyPose( body ).rotation.Rotate( GetBody( body ).m_AngularVelocity ) );
}

// Note: Setting the same velocity again doesn't wake the actor, so it can be done every frame
void PhysicsActor::SetBodyLinearVelocity( u32 body, const Vec3& velocity )
{
	const Vec3 own = GetBodyPose( body ).rotation.Inverse().Rotate( velocity );
	if( own != GetBody( body ).m_LinearVelocity )
	{
		GetMutableBody( body ).m_LinearVelocity = own;
		WakeUp();
	}
}

void PhysicsActor::SetBodyAngularVelocity( u32 body, const Vec3& velocity )
{
	const Vec3 own = GetBodyPose( body ).rotation.Inverse().Rotate( GetBody( body ).m_Mass.RemoveLocked( velocity ) );
	if( own != GetBody( body ).m_AngularVelocity )
	{
		GetMutableBody( body ).m_AngularVelocity = own;
		WakeUp();
	}
}

Vec3 PhysicsActor::GetBodyVelocityAt( u32 body, const Vec3& point ) const
{
	return GetBodyLinearVelocity( body ) + Cross( GetBodyAngularVelocity( body ), point - GetBodyCentroid( body ) );
}

void PhysicsActor::AddBodyForce( u32 body, const Vec3& force )
{
	if( force != Vec3::V_Zero )
	{
		GetMutableBody( body ).m_Force += force;
		WakeUp();
	}
}

void PhysicsActor::AddBodyForceAt( u32 body, const Vec3& force, const Vec3& point )
{
	AddBodyForce( body, force );
	AddBodyTorque( body, Cross( point - GetBodyCentroid( body ), force ) );
}

void PhysicsActor::AddBodyTorque( u32 body, const Vec3& torque )
{
	if( torque != Vec3::V_Zero )
	{
		GetMutableBody( body ).m_Torque += torque;
		WakeUp();
	}
}

void PhysicsActor::ApplyBodyImpulse( u32 body, const Vec3& impulse )
{
	SetBodyLinearVelocity( body, GetBodyLinearVelocity( body ) + impulse * Scalar( GetBody( body ).GetInverseMass() ) );
}

void PhysicsActor::ApplyBodyImpulseAt( u32 body, const Vec3& impulse, const Vec3& point )
{
	const BodyMass& mass = GetBody( body ).m_Mass;
	const Vec3      turn = mass.ApplyInverseInertia( GetBodyPose( body ).rotation * mass.inertiaAxes, Cross( point - GetBodyCentroid( body ), impulse ) );
	ApplyBodyImpulse( body, impulse );
	SetBodyAngularVelocity( body, GetBodyAngularVelocity( body ) + turn );
}

void PhysicsActor::WakeAround()
{
	m_World.WakeAround( *this );
}

Vec3 PhysicsActor::GetLocalCentroid() const
{
	// Note: Measured from the first centroid, so with a single body the result is exact
	const Vec3 first  = GetBody().GetLocalCentroid();
	Vec3       offset = Vec3::V_Zero;
	float      mass   = 0.0f;
	for( const unique<RigidBody>& body : m_Bodies )
	{
		offset += ( body->GetLocalCentroid() - first ) * Scalar( body->GetMass() );
		mass += body->GetMass();
	}
	return first + offset / Scalar( mass );
}

Vec3 PhysicsActor::GetFromCentroid( const RigidBody& body ) const
{
	return m_Pose.rotation.Rotate( body.GetLocalCentroid() - GetLocalCentroid() );
}

BoundingBox PhysicsActor::GetReachedBounds( float margin ) const
{
	if( GetBodyCount() == 1 )
		return GetCollider().GetBounds().Transformed( GetBodyPose( 0 ) ).Grown( GetBody().GetReach() + margin );

	BoundingBox bounds;
	for( u32 i = 0; i < GetShapeCount(); ++i )
	{
		const RigidBody& body  = GetBodyOfShape( i );
		const Collider&  shape = GetCollider().GetShape( i );
		bounds.Add( shape.GetBounds().Transformed( GetBodyPose( body.GetIndex() ) * GetShapePose( i ) ).Grown( body.GetReach() + margin ) );
	}
	return bounds;
}

void PhysicsActor::StartSimulating()
{
	if( HasSimulated() || GetBodyType() == BodyType::Static )
		return;

	for( const unique<RigidBody>& body : m_Bodies )
	{
		body->m_bSimulated = true;
	}
	AddVelocity( m_InitialLinearVelocity, m_InitialAngularVelocity );
}

void PhysicsActor::UpdateColliderPosesFromBodies()
{
	// Note: With a single body, its shapes never move relative to each other
	if( GetBodyCount() == 1 )
		return;

	CompoundCollider& compound = static_cast<CompoundCollider&>( *m_Collider );
	for( u32 i = 0; i < GetShapeCount(); ++i )
	{
		compound.SetShapePose( i, UnTransform( GetLocalPose(), GetBodyOfShape( i ).GetLocalPose() ) * GetShapePose( i ) );
	}
}

void PhysicsActor::ShareStillTime()
{
	if( GetBodyCount() == 1 )
		return;

	float stillTime = GetBody().m_StillTime;
	for( const unique<RigidBody>& body : m_Bodies )
	{
		stillTime = Min( stillTime, body->m_StillTime );
	}
	for( const unique<RigidBody>& body : m_Bodies )
	{
		body->m_StillTime = stillTime;
	}
}

void PhysicsActor::StartStep()
{
	m_PrevPose = m_Pose;
	for( const unique<RigidBody>& body : m_Bodies )
	{
		body->m_PrevLocalPose = body->m_LocalPose;
	}
}

void PhysicsActor::InterpolatePoses( float stepFraction )
{
	bool bMoved = m_Pose != m_PrevPose;
	for( const unique<RigidBody>& body : m_Bodies )
	{
		bMoved = bMoved || body->m_LocalPose != body->m_PrevLocalPose;
	}

	// Note: The centroid of each body has to move straight in the world, which interpolating its local pose wouldn't do when the actor turns.
	// Everything is measured from the actor's previous position, so it is as exact far from the origin
	auto interpolateFn = [this, stepFraction]( const RigidBody& body ) {
		const RigidTransform from     = RigidTransform( Vec3::V_Zero, m_PrevPose.rotation ) * body.m_PrevLocalPose;
		const RigidTransform to       = GetBodyPoseFrom( body.GetIndex(), m_PrevPose.position );
		const Vec3&          centroid = body.m_Mass.centroid;
		const Quat           rotation = Lerp( from.rotation, to.rotation, stepFraction );
		const Vec3           place    = Lerp( TransformPoint( from, centroid ), TransformPoint( to, centroid ), stepFraction );
		return RigidTransform( place - rotation.Rotate( centroid ), rotation );
	};

	// Note: An actor at rest stays exactly where it is, without rounding
	const RigidTransform first = bMoved ? interpolateFn( GetBody() ) : RigidTransform();
	RigidTransform       pose  = m_Pose;
	if( bMoved )
	{
		pose = GetPoseAroundBody( first );
		pose.position += m_PrevPose.position;
	}
	m_bPoseChanged     = m_bPoseChanged || pose != m_InterpolatedPose;
	m_InterpolatedPose = pose;
	for( u32 i = 1; i < GetBodyCount(); ++i )
	{
		RigidBody&           body  = GetMutableBody( i );
		const RigidTransform local = bMoved ? GetLocalPose() * UnTransform( first, interpolateFn( body ) ) : body.m_LocalPose;
		m_bBodiesMoved             = m_bBodiesMoved || local != body.m_InterpolatedLocalPose;

		body.m_InterpolatedLocalPose = local;
	}
}

void PhysicsActor::UpdateEntityPose()
{
	if( !m_bPoseChanged || m_Entity == nullptr )
		return;

	m_bPoseChanged = false;
	m_Entity->SetPoseFromPhysics( m_InterpolatedPose );
}

void PhysicsActor::TakeFromSolver( const SolverBody* solved, const Vec3& origin )
{
	bool       bMoved   = false;
	const Quat previous = GetBodyPoseFrom( 0, origin ).rotation;
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		const RigidTransform pose = GetBodyPoseFrom( i, origin );
		GetMutableBody( i ).TakeVelocityFromSolver( solved[i], pose.rotation );
		bMoved = bMoved || solved[i].GetPose() != pose;
	}
	if( !bMoved )
		return;

	// Note: Only the actor's pose loses precision far from the origin, and all its bodies move with it
	const RigidTransform& first = solved[0].GetPose();
	RigidTransform        pose  = GetPoseAroundBody( first );
	if( first.rotation == previous )
	{
		pose.rotation = m_Pose.rotation;
	}
	m_Pose = RigidTransform( origin + pose.position, pose.rotation );
	for( u32 i = 1; i < GetBodyCount(); ++i )
	{
		GetMutableBody( i ).m_LocalPose = GetLocalPose() * UnTransform( first, solved[i].GetPose() );
	}
}

RigidTransform PhysicsActor::GetPoseAroundBody( const RigidTransform& bodyPose ) const
{
	const Quat rotation = Normalize( bodyPose.rotation * GetLocalPose().rotation.Inverse() );
	return RigidTransform( bodyPose.position - rotation.Rotate( GetLocalPose().position ), rotation );
}

void PhysicsActor::SetSkeleton( unique<Skeleton> skeleton )
{
	m_Skeleton     = std::move( skeleton );
	m_bBodiesMoved = true;
	UpdateSkeletonPose();
}

void PhysicsActor::SetBones( const std::vector<u32>& bones, const Vec3& scale )
{
	m_Bones      = bones;
	m_BonesScale = scale;
}

bool PhysicsActor::MovesBones() const
{
	for( const u32 bone : m_Bones )
	{
		if( bone != ColliderBody::kNoBone )
			return true;
	}
	return false;
}

void PhysicsActor::Editor_DebugDraw() const
{
	for( u32 i = 0; i < GetShapeCount(); ++i )
	{
		const Collider&  shape = m_Collider->GetShape( i );
		const RigidBody& body  = GetBodyOfShape( i );
		shape.Editor_DebugDraw( GetInterpolatedBodyPose( body.GetIndex() ) * GetShapePose( i ), GetDebugColor( shape.GetCollisionFlags(), body ), false );
	}
}

void PhysicsActor::Editor_DebugDraw( const Color& color, bool bDepthTest ) const
{
	for( u32 i = 0; i < GetShapeCount(); ++i )
	{
		m_Collider->GetShape( i ).Editor_DebugDraw( GetInterpolatedBodyPose( GetBodyOfShape( i ).GetIndex() ) * GetShapePose( i ), color, bDepthTest );
	}
}

void PhysicsActor::UpdateSkeletonPose()
{
	if( m_Skeleton == nullptr )
		return;

	// Todo: Blend both, so a character can go from its animation to a ragdoll and back
	if( MovesBones() )
	{
		UpdateBonePosesFromBodies();
	}
	else
	{
		UpdateBonePosesFromAnimation();
	}
	m_bBodiesMoved = false;
	m_AnimationPose.bones.clear();
}

void PhysicsActor::UpdateBonePosesFromBodies()
{
	// Note: A bone without a body keeps its rest pose, relative to its parent bone
	if( m_bBodiesMoved )
	{
		m_Skeleton->SetPose( m_Skeleton->GetData()->GetRestPose(), GetBoneMatricesFromBodies() );
	}
}

void PhysicsActor::UpdateBonePosesFromAnimation()
{
	if( !m_AnimationPose.IsEmpty() )
	{
		m_Skeleton->SetPose( m_AnimationPose );
	}
}

std::vector<BoneMatrix> PhysicsActor::GetBoneMatricesFromBodies() const
{
	const Matrix44 scale = MakeScale( m_BonesScale );
	if( !scale.IsInvertible() )
		return {};

	Skeleton rest;
	rest.SetData( *m_Skeleton->GetData() );

	// Note: How far each body has moved from its rest place, in the model's space. The first body is always at its rest place
	const Matrix44          unscale = Inverse( scale );
	const RigidTransform    toRest  = Inverse( GetLocalPose() );
	std::vector<BoneMatrix> boneMatrices;
	for( u32 i = 0; i < GetBodyCount() && i < m_Bones.size(); ++i )
	{
		const u32 bone = m_Bones[i];
		if( bone >= rest.GetBoneCount() )
			continue;

		const RigidTransform moved = GetBody( i ).m_InterpolatedLocalPose * toRest;
		boneMatrices.push_back( { bone, unscale * GetMatrix44FromScaledTransform( ScaledTransform( moved ) ) * scale * rest.GetObjectMatrix( bone ) } );
	}
	return boneMatrices;
}
