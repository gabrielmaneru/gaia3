#include "blendSpace.h"

#include <core/math/mathHelpers.h>
#include <core/system/log.h>

BlendSpace::Mix BlendSpace::GetMix( float value ) const
{
	GAIA_ASSERT( !points.empty() );

	u32 next = 0;
	while( next < points.size() && points[next].value <= value )
	{
		++next;
	}
	if( next == 0 )
		return { 0, 0, 0.0f };

	const u32 last = next - 1;
	if( next == points.size() || points[last].value == value )
		return { last, last, 0.0f };

	return { last, next, Ramp( value, points[last].value, points[next].value ) };
}
