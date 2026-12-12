#include "fbxTransformParts.h"

#include <math/matrixTransforms.h>

Matrix44 TransformParts::ToMatrix44() const
{
	return MakeTranslation( translation ) * MakeTranslation( rotationOffset ) * MakeTranslation( rotationPivot ) * GetMatrix44FromEuler( preRotation, EulerOrder::XYZ ) * GetMatrix44FromEuler( rotation, rotationOrder ) * Inverse( GetMatrix44FromEuler( postRotation, EulerOrder::XYZ ) ) * MakeTranslation( -rotationPivot ) * MakeTranslation( scalingOffset ) * MakeTranslation( scalingPivot ) * MakeScale( scaling ) * MakeTranslation( -scalingPivot );
}

void TransformParts::SetFromTransform( const ScaledTransform& transform )
{
	// Note: Pre * R * Post^-1 = the transform's rotation
	const Matrix44 rotationMatrix = GetMatrix44FromScaledTransform( ScaledTransform( Vec3::V_Zero, transform.rotation, Vec3::V_One ) );
	rotation                      = GetEulerFromMatrix44( Inverse( GetMatrix44FromEuler( preRotation, EulerOrder::XYZ ) ) * rotationMatrix * GetMatrix44FromEuler( postRotation, EulerOrder::XYZ ), rotationOrder );
	scaling                       = transform.scale;

	// Note: Translation is added last, so it is whatever is left
	translation = Vec3::V_Zero;
	translation = transform.position - Vec3( ToMatrix44().col[3] );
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
