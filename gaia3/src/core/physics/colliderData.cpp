#include "colliderData.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/compoundCollider.h>
#include <core/physics/collider/cylinderCollider.h>
#include <core/physics/collider/hullCollider.h>
#include <core/physics/collider/meshCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/joints/ballJoint.h>
#include <core/physics/joints/hingeJoint.h>
#include <core/physics/joints/springJoint.h>
#include <core/physics/shapes/collisionHull.h>
#include <core/system/log.h>

#include <math.h>

namespace
{
// Where a matrix moves the axes of a rotation, and how long each axis ends up
struct MovedAxes
{
	Quat rotation;
	Vec3 stretch;
	bool bMirrored = false;
};

// Note: A matrix that stretches can leave the axes without right angles, so only Y keeps its exact direction. A matrix that mirrors flips
// X, so that angles around X keep their sign
MovedAxes MoveAxes( const Matrix44& matrix, const Quat& rotation )
{
	const Vec3 right = TransformDirection( matrix, rotation.Rotate( Vec3::V_Right ) );
	const Vec3 up    = TransformDirection( matrix, rotation.Rotate( Vec3::V_Up ) );
	const Vec3 back  = TransformDirection( matrix, rotation.Rotate( Vec3::V_Back ) );

	MovedAxes moved;
	moved.stretch   = Vec3( right.Length(), up.Length(), back.Length() );
	moved.bMirrored = Cross( right, up ).Dot( back ) < 0.0f;

	Vec3       anyRight;
	Vec3       anyBack;
	const Vec3 unitUp = NormalizeSafe( up, Vec3::V_Up );
	GetPerpendicularAxes( unitUp, anyRight, anyBack );
	const Vec3 side      = moved.bMirrored ? -right : right;
	const Vec3 unitRight = NormalizeSafe( side - unitUp * Scalar( side.Dot( unitUp ) ), anyRight );

	Matrix33 axes;
	axes[0]        = unitRight;
	axes[1]        = unitUp;
	axes[2]        = Cross( unitRight, unitUp );
	moved.rotation = GetQuatFromMatrix33( axes );
	return moved;
}
} // namespace

void ColliderShape::Transform( const Matrix44& matrix )
{
	if( type == ColliderType::Hull )
	{
		hull = hull.Transformed( matrix );
		return;
	}

	const MovedAxes moved  = MoveAxes( matrix, pose.rotation );
	const float     across = Max( moved.stretch.x, moved.stretch.z );
	pose                   = RigidTransform( TransformPoint( matrix, pose.position ), moved.rotation );
	size                   = size * moved.stretch;
	radius *= type == ColliderType::Sphere ? Max( across, moved.stretch.y ) : across;
	height *= moved.stretch.y;
}

void ColliderJoint::Editor_Transform( const Matrix44& matrix )
{
	const MovedAxes moved = MoveAxes( matrix, place.rotation );
	place                 = RigidTransform( TransformPoint( matrix, place.position ), moved.rotation );
	if( moved.bMirrored && type == JointType::Ball )
	{
		// Note: A mirror keeps the turn around X, and reverses the turns around Y and Z
		middle             = Quat( middle.x, -middle.y, -middle.z, middle.w );
		const float before = lowest;
		lowest             = -highest;
		highest            = -before;
	}

	const float stretch = cbrtf( moved.stretch.x * moved.stretch.y * moved.stretch.z );
	end                 = TransformPoint( matrix, end );
	length *= stretch;
	shortest *= stretch;
	longest = longest == FLT_MAX ? FLT_MAX : longest * stretch;
}

std::vector<const ColliderShape*> ColliderData::GetShapes() const
{
	std::vector<const ColliderShape*> shapes;
	for( const ColliderBody& body : bodies )
	{
		for( const ColliderShape& shape : body.shapes )
		{
			shapes.push_back( &shape );
		}
	}
	return shapes;
}

unique<Collider> MakeCollider( ColliderType type )
{
	switch( type )
	{
	case ColliderType::Sphere:
		return new_unique<SphereCollider>();
	case ColliderType::Box:
	case ColliderType::Hull:
	case ColliderType::Triangle:
		break;
	case ColliderType::Capsule:
		return new_unique<CapsuleCollider>();
	case ColliderType::Mesh:
		return new_unique<MeshCollider>();
	case ColliderType::Compound:
		return new_unique<CompoundCollider>();
	case ColliderType::Cylinder:
		return new_unique<CylinderCollider>();
	}
	return new_unique<BoxCollider>();
}

unique<Collider> MakeCollider( const ColliderShape& shape, const Vec3& scale, RigidTransform& outPose )
{
	outPose = RigidTransform::V_Identity;
	if( shape.type == ColliderType::Hull )
		return new_unique<HullCollider>( new_shared<CollisionHull>( shape.hull, scale ) );

	ColliderShape scaled = shape;
	scaled.Transform( MakeScale( scale ) );
	outPose                   = scaled.pose;
	unique<Collider> collider = MakeCollider( shape.type );
	collider->SetShapeSize( { scaled.size, scaled.radius, scaled.height }, Vec3::V_One );
	return collider;
}

unique<Collider> MakeCollider( const ColliderData& data, const Vec3& scale, std::vector<u32>& outBodies )
{
	outBodies.clear();
	unique<CompoundCollider> compound = new_unique<CompoundCollider>();
	for( u32 i = 0; i < data.bodies.size(); ++i )
	{
		for( const ColliderShape& shape : data.bodies[i].shapes )
		{
			RigidTransform   pose;
			unique<Collider> collider = MakeCollider( shape, scale, pose );
			compound->AddShape( std::move( collider ), pose, shape.density );
			outBodies.push_back( i );
		}
	}
	return compound;
}

unique<Joint> MakeJoint( const ColliderJoint& joint, PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const RigidTransform& model )
{
	const RigidTransform place = model * joint.place;
	unique<Joint>        made;
	if( joint.type == JointType::Ball )
	{
		unique<BallJoint> ball  = new_unique<BallJoint>( first, firstBody, second, secondBody, place );
		RigidTransform    frame = ball->GetFirstFrame();
		frame.rotation          = frame.rotation * joint.middle;
		ball->SetFirstFrame( frame );
		ball->SetCone( joint.cone );
		ball->SetTwist( joint.lowest, joint.highest );
		made = std::move( ball );
	}
	else if( joint.type == JointType::Hinge )
	{
		unique<HingeJoint> hinge = new_unique<HingeJoint>( first, firstBody, second, secondBody, place );
		hinge->SetRange( joint.lowest, joint.highest );
		hinge->SetMotor( joint.motorSpeed, joint.motorTorque );
		made = std::move( hinge );
	}
	else
	{
		unique<SpringJoint> spring = new_unique<SpringJoint>( first, firstBody, second, secondBody, place.position, TransformPoint( model, joint.end ) );
		spring->SetLength( joint.length );
		spring->SetSpring( joint.frequency, joint.damping );
		spring->SetRange( joint.shortest, joint.longest );
		made = std::move( spring );
	}
	made->SetFriction( joint.friction );
	made->SetBodiesCollide( joint.bBodiesCollide );
	return made;
}
