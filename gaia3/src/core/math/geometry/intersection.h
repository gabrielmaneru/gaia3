#pragma once

#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/capsule.h>
#include <core/math/shapes/frustum.h>
#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/plane.h>
#include <core/math/shapes/segment.h>
#include <core/math/shapes/sphere.h>
#include <core/math/shapes/triangle.h>
#include <core/math/vector.h>
#include <core/system/types.h>

// Note: Whether two shapes share any point, touching counts. A triangle is only its surface
bool Intersects( const Sphere& first, const Sphere& second );
bool Intersects( const AxisAlignedBox& first, const AxisAlignedBox& second );

// Note: Separating axes, the 3 of each box and the 9 crosses of one's axes with the other's. A cross of near
// parallel axes is skipped, the boxes' own axes separate those
bool Intersects( const OrientedBox& first, const OrientedBox& second );

bool Intersects( const Capsule& first, const Capsule& second );
bool Intersects( const Sphere& sphere, const AxisAlignedBox& box );
bool Intersects( const Sphere& sphere, const OrientedBox& box );
bool Intersects( const Capsule& capsule, const Sphere& sphere );
bool Intersects( const Capsule& capsule, const AxisAlignedBox& box );
bool Intersects( const Capsule& capsule, const OrientedBox& box );
bool Intersects( const Triangle& triangle, const Sphere& sphere );

// Note: Separating axes, the box's 3, the triangle's normal and the 9 crosses of its edges with the box's axes
bool Intersects( const Triangle& triangle, const AxisAlignedBox& box );
bool Intersects( const Triangle& triangle, const OrientedBox& box );

inline bool Intersects( const AxisAlignedBox& box, const Sphere& sphere ) { return Intersects( sphere, box ); }
inline bool Intersects( const OrientedBox& box, const Sphere& sphere ) { return Intersects( sphere, box ); }
inline bool Intersects( const Sphere& sphere, const Capsule& capsule ) { return Intersects( capsule, sphere ); }
inline bool Intersects( const AxisAlignedBox& box, const Capsule& capsule ) { return Intersects( capsule, box ); }
inline bool Intersects( const OrientedBox& box, const Capsule& capsule ) { return Intersects( capsule, box ); }
inline bool Intersects( const Sphere& sphere, const Triangle& triangle ) { return Intersects( triangle, sphere ); }
inline bool Intersects( const AxisAlignedBox& box, const Triangle& triangle ) { return Intersects( triangle, box ); }
inline bool Intersects( const OrientedBox& box, const Triangle& triangle ) { return Intersects( triangle, box ); }

enum class PlaneSide : u8
{
	Front,
	Behind,
	Crossing
};

// Note: Crossing when any of the shape is on the plane, as touching counts
PlaneSide GetPlaneSide( const Plane& plane, const Segment& segment );
PlaneSide GetPlaneSide( const Plane& plane, const Triangle& triangle );
PlaneSide GetPlaneSide( const Plane& plane, const Sphere& sphere );
PlaneSide GetPlaneSide( const Plane& plane, const AxisAlignedBox& box );
PlaneSide GetPlaneSide( const Plane& plane, const OrientedBox& box );
PlaneSide GetPlaneSide( const Plane& plane, const Capsule& capsule );

enum class FrustumSide : u8
{
	Inside,
	Outside,
	Crossing
};

// Note: Inside or outside, a point on a plane is inside
FrustumSide GetFrustumSide( const Frustum& frustum, const Vec3& point );

// Note: Each plane is tested alone, so a shape outside near an edge or a corner can still be crossing. Culling then
// draws a little more, never less
FrustumSide GetFrustumSide( const Frustum& frustum, const Sphere& sphere );
FrustumSide GetFrustumSide( const Frustum& frustum, const AxisAlignedBox& box );
FrustumSide GetFrustumSide( const Frustum& frustum, const OrientedBox& box );
