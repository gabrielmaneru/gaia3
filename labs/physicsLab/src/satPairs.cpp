#include "satPairs.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>

#include <math.h>

std::vector<SatPair> MakeSatPairs()
{
	constexpr float kDepth = 0.06f;
	constexpr float kSmall = 0.35f;
	const Vec3      wide( 0.6f, 0.25f, 0.6f );
	const Vec3      small = Vec3::V_One * Scalar( kSmall );
	const Vec3      rod( 0.8f, 0.2f, 0.2f );

	// Note: How far an edge and a corner of the small box are from its center
	const float toEdge   = kSmall * sqrtf( 2.0f );
	const float toCorner = kSmall * sqrtf( 3.0f );

	auto addTurned = []( const Vec3& euler, float height ) { return RigidTransform( Vec3( 0.0f, height, 0.0f ), GetQuatFromEuler( euler ) ); };

	// Note: Leaning back this much puts the corner of a box turned 45 degrees under its center
	const float toCornerAngle = ToDegrees( atanf( 1.0f / sqrtf( 2.0f ) ) );

	// Note: The two rods stand on their edges, across each other
	const Quat alongX = GetQuatFromEuler( Vec3( 45.0f, 0.0f, 0.0f ) );
	const Quat alongZ = GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) * alongX;
	const Vec3 overRod( 0.0f, 2.0f * rod.y * sqrtf( 2.0f ) - kDepth, 0.0f );

	std::vector<SatPair> pairs;
	pairs.push_back( { "Box on box", wide, small, Quat::V_Identity, addTurned( Vec3::V_Zero, wide.y + kSmall - kDepth ), 4 } );
	pairs.push_back( { "Turned 45 degrees", Vec3( 0.45f, 0.25f, 0.45f ), Vec3( 0.45f, 0.25f, 0.45f ), Quat::V_Identity, addTurned( Vec3( 0.0f, 45.0f, 0.0f ), 0.5f - kDepth ), 4 } );
	pairs.push_back( { "Corner on a face", wide, small, Quat::V_Identity, RigidTransform( Vec3( 0.0f, wide.y + toCorner - kDepth, 0.0f ), GetQuatFromEuler( Vec3( toCornerAngle, 0.0f, 0.0f ) ) * GetQuatFromEuler( Vec3( 0.0f, 0.0f, 45.0f ) ) ), 1 } );
	pairs.push_back( { "Edge on a face", wide, small, Quat::V_Identity, addTurned( Vec3( 0.0f, 0.0f, 45.0f ), wide.y + toEdge - kDepth ), 2 } );
	pairs.push_back( { "Edge against edge", rod, rod, alongX, RigidTransform( overRod, alongZ ), 1 } );
	return pairs;
}
