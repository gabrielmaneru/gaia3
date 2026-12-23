#pragma once

#include <core/system/types.h>

#include <vector>

class RigidBody;

// Dynamic bodies that can push each other, as they touch or are joined, even through others. So they can only sleep together
struct Island
{
	std::vector<RigidBody*> bodies;

	// Note: The least of them and of the Kinematic ones that touch them, as any that moves can push the others
	float stillTime = 0.0f;
};

// Splits bodies into islands. Each one starts alone, and every contact or joint makes one island of those of its two bodies.
// Each body is linked to another of its island, all the way to the first one, so joining two islands is linking their firsts
class IslandFinder
{
public:
	// Note: The bodies have to stay the same until it ends
	explicit IslandFinder( const std::vector<RigidBody*>& bodies );

	// Note: Two that touch or are joined. A null or Static one joins nothing, as it never moves. Nothing moves a Kinematic one
	// either, but the other can't have been still for longer than it
	void Join( const RigidBody* first, const RigidBody* second );

	// Note: In the order of their first bodies
	std::vector<Island> GetIslands();

private:
	bool IsDynamic( const RigidBody* body ) const;
	u32  FindFirst( u32 index );
	void LimitStillTime( const RigidBody& body, const RigidBody* other );

	const std::vector<RigidBody*>& m_Bodies;

	// Note: One for each body, its own index for the first of an island
	std::vector<u32> m_Links;

	// Note: One for each body
	std::vector<float> m_StillTimes;
};
