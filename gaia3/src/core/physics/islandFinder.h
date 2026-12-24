#pragma once

#include <core/system/types.h>

#include <vector>

class RigidBody;

// Dynamic bodies that touch or are joined, directly or through others. They can push each other, so they sleep together
struct Island
{
	std::vector<RigidBody*> bodies;

	// Note: The shortest time any of them has been still, also counting the Kinematic bodies that touch them
	float stillTime = 0.0f;
};

// Splits bodies into islands. Each body starts alone, and each contact or joint merges the islands of its two bodies. A body links to an
// earlier body of its island, up to the first one, so merging two islands only links their first bodies
class IslandFinder
{
public:
	// Note: The bodies can't change until it ends
	explicit IslandFinder( const std::vector<RigidBody*>& bodies );

	// Note: For two bodies that touch or are joined. Null and Static bodies join nothing. A Kinematic body doesn't join either, but the other
	// can't have been still for longer than it
	void Join( const RigidBody* first, const RigidBody* second );

	// Note: In the order of the first body of each island
	std::vector<Island> GetIslands();

private:
	bool IsDynamic( const RigidBody* body ) const;
	u32  FindFirst( u32 index );
	void LimitStillTime( const RigidBody& body, const RigidBody* other );

	const std::vector<RigidBody*>& m_Bodies;

	// Note: The link of each body. The first of an island links to itself
	std::vector<u32> m_Links;

	// Note: The still time of each body
	std::vector<float> m_StillTimes;
};
