#pragma once

#include <core/system/rtti.h>
#include <core/system/types.h>

// What happens between two colliders that touch, the weakest first
enum class CollisionResponse : u8
{
	Ignore,
	Detect, // Pushes nothing, and both are told when they start and stop touching
	Resolve // Pushes them apart
};

// What a collider is, and how it responds to each type it meets. Each type is one of 32 flags
struct CollisionFlags
{
	RTTI_DECLARE_TYPE( CollisionFlags )
public:
	static constexpr u32 kCount = 32;
	static constexpr u32 kAll   = ~0u;

	// Note: What it is
	u32 types = 1;

	// Note: The types it responds to each way, and those in neither are ignored
	u32 resolve = kAll;
	u32 detect  = 0;

	// Note: To every one of those types
	void SetResponse( u32 otherTypes, CollisionResponse response );

	// Note: What both agree on, the weaker of the two. One with several types gets the strongest of its types
	CollisionResponse GetResponse( const CollisionFlags& other ) const;

	bool operator==( const CollisionFlags& other ) const { return types == other.types && resolve == other.resolve && detect == other.detect; }
};
