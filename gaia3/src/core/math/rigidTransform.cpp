#include "rigidTransform.h"

#include <core/math/quaternionTransforms.h>
#include <core/math/scaledTransform.h>

RigidTransform::RigidTransform( const ScaledTransform& transform )
    : position( transform.position ), rotation( transform.rotation ) {}

RigidTransform RigidTransform::operator*( const RigidTransform& rhs ) const
{
	RigidTransform result( *this );
	return result *= rhs;
}

RigidTransform& RigidTransform::operator*=( const RigidTransform& rhs )
{
	position += Normalize( rotation ).Rotate( rhs.position );
	rotation = Normalize( rotation * rhs.rotation );
	return *this;
}
