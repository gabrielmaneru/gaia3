#include "modelDefinition.h"

std::string ModelDefinition::LinkSkeleton( const SkeletonHierarchy& hierarchy )
{
	dofData.clipBones.clear();
	for( const SkeletonHierarchy::Bone& bone : hierarchy.bones )
	{
		dofData.clipBones.push_back( skeletonData.FindBone( bone.name ) );
	}

	SkeletonHierarchy own;
	for( const BoneData& bone : skeletonData.bones )
	{
		own.bones.push_back( { bone.name, bone.parent } );
	}
	const std::string difference = hierarchy.FindDifference( own );
	if( !difference.empty() )
	{
		dofData.clipBones.assign( hierarchy.bones.size(), SkeletonData::kNoParent );
	}
	return difference;
}

bool ModelDefinition::Fits( const MatrixPalette& pose ) const
{
	return !pose.IsEmpty() && pose.matrices.size() == palette.entries.size();
}

BoundingBox ModelDefinition::GetPosedBounds( const MatrixPalette& pose ) const
{
	return Fits( pose ) ? pose.GetPosedBounds( bounds ) : bounds;
}
