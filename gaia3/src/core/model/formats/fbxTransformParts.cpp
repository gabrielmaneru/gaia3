#include "fbxTransformParts.h"

#include <core/math/matrixTransforms.h>

Matrix44 TransformParts::ToMatrix44() const
{
	return MakeTranslation( translation ) * MakeTranslation( rotationOffset ) * MakeTranslation( rotationPivot ) * GetMatrix44FromEuler( preRotation, EulerOrder::XYZ ) * GetMatrix44FromEuler( rotation, rotationOrder ) * Inverse( GetMatrix44FromEuler( postRotation, EulerOrder::XYZ ) ) * MakeTranslation( -rotationPivot ) * MakeTranslation( scalingOffset ) * MakeTranslation( scalingPivot ) * MakeScale( scaling ) * MakeTranslation( -scalingPivot );
}

void TransformParts::SetPart( std::string_view property, const Vec3& value )
{
	if( property == "Lcl Translation" )
	{
		translation = value;
	}
	else if( property == "Lcl Rotation" )
	{
		rotation = value;
	}
	else if( property == "Lcl Scaling" )
	{
		scaling = value;
	}
}

bool TransformParts::IsPlain() const
{
	const Vec3 zero = Vec3::V_Zero;
	return preRotation == zero && postRotation == zero && rotationOffset == zero && rotationPivot == zero && scalingOffset == zero && scalingPivot == zero;
}
