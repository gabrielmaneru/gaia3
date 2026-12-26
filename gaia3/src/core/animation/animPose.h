#pragma once

#include <core/animation/dofSet.h>
#include <core/model/dofData.h>
#include <core/model/skeletonData.h>

#include <vector>

// What the animation of one frame wrote, dof by dof. It has no weights: what blends writes the result
class AnimPose
{
public:
	// Note: Starts without any dof
	AnimPose() = default;
	explicit AnimPose( const DofData& dofData );

	// Note: A pose without any dof that goes over this one, so what nobody writes in it has the values of this one
	AnimPose GetEmptyOver() const;

	// Note: The dofs that someone wrote
	const DofSet& GetWritten() const { return m_Written; }
	bool          Has( DofId id ) const { return m_Written.Has( id ); }

	u64 GetBoneCount() const { return m_Values.size(); }

	// Note: The bone of the model for a bone of a clip. It isn't in the pose when the model doesn't have that bone
	u32 GetClipBone( u32 bone ) const;

	// Note: The dofs that nobody wrote have their default, or the value of the pose under this one
	const ScaledTransform& GetValues( u32 bone ) const { return m_Values[bone]; }

	// Note: Takes that dof from the transform. Everything that is written goes through here
	void Write( DofId id, const ScaledTransform& values );

	// Note: Writes the dofs that the other has over the ones here. With a mask, only those that are in it
	void WriteOver( const AnimPose& other );
	void WriteOver( const AnimPose& other, const DofSet& mask );

	// Note: Only for the end, when nobody writes anymore
	SkeletonPose GetSkeletonPose() const { return SkeletonPose{ m_Values }; }

private:
	// Note: Those of each bone
	std::vector<ScaledTransform> m_Values;
	DofSet                       m_Written;

	// Note: Those of the DofData, so a pose doesn't live longer than its model. Null when the clips have the bones of the model
	const std::vector<u32>* m_ClipBones = nullptr;
};
