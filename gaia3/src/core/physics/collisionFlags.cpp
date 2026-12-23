#include "collisionFlags.h"

#include <core/math/mathHelpers.h>

RTTI_DEFINE_TYPE( CollisionFlags,
                  RTTI_PROPERTY( types ),
                  RTTI_PROPERTY( resolve ),
                  RTTI_PROPERTY( detect ) )

namespace
{
CollisionResponse GetResponseTo( const CollisionFlags& flags, u32 otherTypes )
{
	if( ( flags.resolve & otherTypes ) != 0 )
		return CollisionResponse::Resolve;

	return ( flags.detect & otherTypes ) != 0 ? CollisionResponse::Detect : CollisionResponse::Ignore;
}
} // namespace

void CollisionFlags::SetResponse( u32 otherTypes, CollisionResponse response )
{
	resolve = response == CollisionResponse::Resolve ? resolve | otherTypes : resolve & ~otherTypes;
	detect  = response == CollisionResponse::Detect ? detect | otherTypes : detect & ~otherTypes;
}

CollisionResponse CollisionFlags::GetResponse( const CollisionFlags& other ) const
{
	return Min( GetResponseTo( *this, other.types ), GetResponseTo( other, types ) );
}
