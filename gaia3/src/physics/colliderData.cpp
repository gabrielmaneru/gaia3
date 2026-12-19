#include "colliderData.h"

#include <core/log.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/hullCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/joints/ballJoint.h>
#include <physics/joints/hingeJoint.h>
#include <physics/joints/springJoint.h>
#include <physics/shapes/collisionHull.h>

#include <math.h>

namespace
{
// Where the axes of a rotation go with a matrix, and how long each one is there
struct MovedAxes
{
	Quat rotation;
	Vec3 stretch;
	bool bMirrored = false;
};

// Note: A matrix that stretches can leave them without right angles, so only Y stays along its own. A mirrored one turns X
// around, so what turns around X still does it the same way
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

void ColliderJoint::Transform( const Matrix44& matrix )
{
	const MovedAxes moved = MoveAxes( matrix, place.rotation );
	place                 = RigidTransform( TransformPoint( matrix, place.position ), moved.rotation );
	if( moved.bMirrored && type == ColliderJointType::Ball )
	{
		// Note: Around X it turns the same way, and around the others the other way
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

unique<Collider> MakeCollider( const ColliderShape& shape, const Vec3& scale, RigidTransform& outPose )
{
	outPose = RigidTransform::V_Identity;
	if( shape.type == ColliderType::Hull )
		return new_unique<HullCollider>( new_shared<CollisionHull>( shape.hull, scale ) );

	constexpr float kMinSize = 0.001f;

	ColliderShape scaled = shape;
	scaled.Transform( MakeScale( scale ) );
	outPose                = scaled.pose;
	const float radius     = Max( scaled.radius, kMinSize );
	const float halfHeight = Max( scaled.height * 0.5f, kMinSize );
	switch( shape.type )
	{
	case ColliderType::Sphere:
		return new_unique<SphereCollider>( radius );
	case ColliderType::Capsule:
		return new_unique<CapsuleCollider>( radius, Max( halfHeight - radius, 0.0f ) );
	case ColliderType::Cylinder:
		return new_unique<CylinderCollider>( radius, halfHeight );
	default:
		GAIA_ASSERT( shape.type == ColliderType::Box );
		return new_unique<BoxCollider>( Max( scaled.size * Scalar( 0.5f ), Vec3( kMinSize, kMinSize, kMinSize ) ) );
	}
}

unique<Joint> MakeJoint( const ColliderJoint& joint, RigidBody* first, RigidBody* second, const RigidTransform& model )
{
	const RigidTransform place = model * joint.place;
	unique<Joint>        made;
	if( joint.type == ColliderJointType::Ball )
	{
		unique<BallJoint> ball  = new_unique<BallJoint>( first, second, place );
		RigidTransform    frame = ball->GetFirstFrame();
		frame.rotation          = frame.rotation * joint.middle;
		ball->SetFirstFrame( frame );
		ball->SetCone( joint.cone );
		ball->SetTwist( joint.lowest, joint.highest );
		made = std::move( ball );
	}
	else if( joint.type == ColliderJointType::Hinge )
	{
		unique<HingeJoint> hinge = new_unique<HingeJoint>( first, second, place );
		hinge->SetRange( joint.lowest, joint.highest );
		hinge->SetMotor( joint.motorSpeed, joint.motorTorque );
		made = std::move( hinge );
	}
	else
	{
		unique<SpringJoint> spring = new_unique<SpringJoint>( first, second, place.position, TransformPoint( model, joint.end ) );
		spring->SetLength( joint.length );
		spring->SetSpring( joint.frequency, joint.damping );
		spring->SetRange( joint.shortest, joint.longest );
		made = std::move( spring );
	}
	made->SetFriction( joint.friction );
	made->SetBodiesCollide( joint.bBodiesCollide );
	return made;
}
