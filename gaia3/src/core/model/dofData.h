#pragma once

#include <core/math/scaledTransform.h>
#include <core/system/types.h>

#include <vector>

struct SkeletonData;

// A part of a bone that can be animated by itself. A rotation is a single one, as its three angles only make sense together
enum class DofKind : u8
{
	Position,
	Rotation,
	Scale
};

constexpr DofKind kDofKinds[] = { DofKind::Position, DofKind::Rotation, DofKind::Scale };

// The number of a dof in its model. It changes when the bones do, so it isn't for files
using DofId = u32;

constexpr u32 kDofsPerBone = 3;

constexpr DofId   GetDofId( u32 bone, DofKind kind ) { return bone * kDofsPerBone + static_cast<u32>( kind ); }
constexpr u32     GetDofBone( DofId id ) { return id / kDofsPerBone; }
constexpr DofKind GetDofKind( DofId id ) { return static_cast<DofKind>( id % kDofsPerBone ); }

// The dofs that the clips of a model can animate, with the values they have when nobody does. It is made from the bones once, so the animation
// doesn't need the skeleton until it poses it
struct DofData
{
	DofData() = default;
	explicit DofData( const SkeletonData& skeletonData );

	// Note: Those of each bone
	std::vector<ScaledTransform> defaults;

	// Note: The bone of the model for each one of its .skel, which are the bones that the clips of a .clips have. It is empty when the clips
	// already have those of the model
	std::vector<u32> clipBones;
};
