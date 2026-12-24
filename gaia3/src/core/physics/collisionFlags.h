#pragma once

#include <core/system/rtti.h>
#include <core/system/types.h>

// What two touching colliders do to each other, from the weakest to the strongest
enum class CollisionResponse : u8
{
	Ignore,
	Detect, // Nothing is pushed, but both entities are told when the touch starts and ends
	Resolve // Pushes them apart
};

// What a collider is and how it responds to each type of collider. There are 32 types, one per bit
struct CollisionFlags
{
	RTTI_DECLARE_TYPE( CollisionFlags )
public:
	static constexpr u32 kCount = 32;
	static constexpr u32 kAll   = ~0u;

	// Note: The types that this collider is
	u32 types = 1;

	// Note: The types it resolves and the types it detects. It ignores the rest
	u32 resolve = kAll;
	u32 detect  = 0;

	// Note: Sets the same response for all of otherTypes
	void SetResponse( u32 otherTypes, CollisionResponse response );

	// Note: The weaker of the two responses. A collider with several types uses the strongest response of its types
	CollisionResponse GetResponse( const CollisionFlags& other ) const;

	bool operator==( const CollisionFlags& other ) const { return types == other.types && resolve == other.resolve && detect == other.detect; }
};
