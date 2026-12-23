#include "modelDefinition.h"

bool ModelDefinition::Fits( const MatrixPalette& pose ) const
{
	return !pose.IsEmpty() && pose.matrices.size() == palette.entries.size();
}

BoundingBox ModelDefinition::GetPosedBounds( const MatrixPalette& pose ) const
{
	return Fits( pose ) ? pose.GetPosedBounds( bounds ) : bounds;
}
