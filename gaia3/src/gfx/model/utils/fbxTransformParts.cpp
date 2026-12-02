#include "fbxTransformParts.h"

namespace
{
Matrix44 MakeTranslation( const Vec3& offset )
{
	Matrix44 matrix;
	matrix.col[3] = Vec4( offset, 1.0f );
	return matrix;
}

Matrix44 MakeScale( const Vec3& scale )
{
	Matrix44 matrix;
	matrix.col[0].x = scale.x;
	matrix.col[1].y = scale.y;
	matrix.col[2].z = scale.z;
	return matrix;
}
} // namespace

Matrix44 TransformParts::ToMatrix44() const
{
	return MakeTranslation( translation ) * MakeTranslation( rotationOffset ) * MakeTranslation( rotationPivot ) * MakeEulerRotation( preRotation, EulerOrder::XYZ ) * MakeEulerRotation( rotation, rotationOrder ) * MakeEulerRotation( postRotation, EulerOrder::XYZ ).Inverse() * MakeTranslation( -rotationPivot ) * MakeTranslation( scalingOffset ) * MakeTranslation( scalingPivot ) * MakeScale( scaling ) * MakeTranslation( -scalingPivot );
}

void TransformParts::SetFromTransform( const Transform& transform )
{
	// Note: Pre * R * Post^-1 = the transform's rotation
	const Matrix44 rotationMatrix = Transform( Vec3::V_Zero, transform.rotation, Vec3::V_One ).ToMatrix44();
	rotation                      = GetEulerDegrees( MakeEulerRotation( preRotation, EulerOrder::XYZ ).Inverse() * rotationMatrix * MakeEulerRotation( postRotation, EulerOrder::XYZ ), rotationOrder );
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
