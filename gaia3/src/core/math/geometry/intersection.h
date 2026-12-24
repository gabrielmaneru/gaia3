#pragma once

#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/capsule.h>
#include <core/math/shapes/cylinder.h>
#include <core/math/shapes/frustum.h>
#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/plane.h>
#include <core/math/shapes/segment.h>
#include <core/math/shapes/sphere.h>
#include <core/math/shapes/triangle.h>
#include <core/math/vector.h>
#include <core/system/types.h>

// Note: Whether two shapes share any point, also when they only touch. A triangle is only a surface
bool Intersects( const Sphere& first, const Sphere& second );
bool Intersects( const AxisAlignedBox& first, const AxisAlignedBox& second );

// Note: Separating axis theorem: the 3 axes of each box, and the 9 cross products between them. Cross products of nearly parallel axes are
// skipped, as the boxes' own axes already test those directions
bool Intersects( const OrientedBox& first, const OrientedBox& second );

bool Intersects( const AxisAlignedBox& first, const OrientedBox& second );
bool Intersects( const Capsule& first, const Capsule& second );
bool Intersects( const Sphere& sphere, const AxisAlignedBox& box );
bool Intersects( const Sphere& sphere, const OrientedBox& box );
bool Intersects( const Capsule& capsule, const Sphere& sphere );
bool Intersects( const Capsule& capsule, const AxisAlignedBox& box );
bool Intersects( const Capsule& capsule, const OrientedBox& box );
bool Intersects( const Triangle& triangle, const Sphere& sphere );
bool Intersects( const Triangle& triangle, const Capsule& capsule );

// Note: Separating axis theorem: both normals, the 9 cross products of their edges and, for triangles on the same plane, the sides of each
bool Intersects( const Triangle& first, const Triangle& second );

// Note: Separating axis theorem: the 3 axes of the box, the triangle's normal, and the 9 cross products of its edges with the box's axes
bool Intersects( const Triangle& triangle, const AxisAlignedBox& box );
bool Intersects( const Triangle& triangle, const OrientedBox& box );

inline bool Intersects( const OrientedBox& first, const AxisAlignedBox& second ) { return Intersects( second, first ); }
inline bool Intersects( const AxisAlignedBox& box, const Sphere& sphere ) { return Intersects( sphere, box ); }
inline bool Intersects( const OrientedBox& box, const Sphere& sphere ) { return Intersects( sphere, box ); }
inline bool Intersects( const Sphere& sphere, const Capsule& capsule ) { return Intersects( capsule, sphere ); }
inline bool Intersects( const AxisAlignedBox& box, const Capsule& capsule ) { return Intersects( capsule, box ); }
inline bool Intersects( const OrientedBox& box, const Capsule& capsule ) { return Intersects( capsule, box ); }
inline bool Intersects( const Sphere& sphere, const Triangle& triangle ) { return Intersects( triangle, sphere ); }
inline bool Intersects( const Capsule& capsule, const Triangle& triangle ) { return Intersects( triangle, capsule ); }
inline bool Intersects( const AxisAlignedBox& box, const Triangle& triangle ) { return Intersects( triangle, box ); }
inline bool Intersects( const OrientedBox& box, const Triangle& triangle ) { return Intersects( triangle, box ); }

enum class PlaneSide : u8
{
	Front,
	Behind,
	Crossing
};

// Note: A shape that only touches the plane is crossing it
PlaneSide GetPlaneSide( const Plane& plane, const Segment& segment );
PlaneSide GetPlaneSide( const Plane& plane, const Triangle& triangle );
PlaneSide GetPlaneSide( const Plane& plane, const Sphere& sphere );
PlaneSide GetPlaneSide( const Plane& plane, const AxisAlignedBox& box );
PlaneSide GetPlaneSide( const Plane& plane, const OrientedBox& box );
PlaneSide GetPlaneSide( const Plane& plane, const Capsule& capsule );
PlaneSide GetPlaneSide( const Plane& plane, const Cylinder& cylinder );

enum class FrustumSide : u8
{
	Inside,
	Outside,
	Crossing
};

// Note: Only gives Inside or Outside. A point on a plane is inside
FrustumSide GetFrustumSide( const Frustum& frustum, const Vec3& point );

// Note: Each plane is tested alone, so a shape just outside an edge or a corner can still count as crossing. That only makes the culling
// draw a bit more
FrustumSide GetFrustumSide( const Frustum& frustum, const Sphere& sphere );
FrustumSide GetFrustumSide( const Frustum& frustum, const AxisAlignedBox& box );
FrustumSide GetFrustumSide( const Frustum& frustum, const OrientedBox& box );
FrustumSide GetFrustumSide( const Frustum& frustum, const Capsule& capsule );
FrustumSide GetFrustumSide( const Frustum& frustum, const Triangle& triangle );
FrustumSide GetFrustumSide( const Frustum& frustum, const Cylinder& cylinder );
