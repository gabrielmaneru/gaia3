#include "animation.h"

#include <math/mathHelpers.h>

#include <algorithm>
#include <cmath>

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

// Note: 0 for X, 1 for Y and 2 for Z
Matrix44 MakeAxisRotation( int axis, float degrees )
{
	const float c = cosf( ToRadians( degrees ) );
	const float s = sinf( ToRadians( degrees ) );
	const int   a = ( axis + 1 ) % 3;
	const int   b = ( axis + 2 ) % 3;

	Matrix44 matrix;
	( &matrix.col[a].x )[a] = c;
	( &matrix.col[a].x )[b] = s;
	( &matrix.col[b].x )[a] = -s;
	( &matrix.col[b].x )[b] = c;
	return matrix;
}

// Note: Columns are stored one after the other
float GetElement( const Matrix44& matrix, int row, int column )
{
	return ( &matrix.col[column].x )[row];
}

const int* GetOrderAxes( int order )
{
	static constexpr int kAxesByOrder[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 2, 0 }, { 1, 0, 2 }, { 2, 0, 1 }, { 2, 1, 0 } };
	return kAxesByOrder[order >= 0 && order < 6 ? order : 0];
}

// Note: A constant key keeps the bit kTangentAuto shares with kConstantNext
void SetUserTangent( AnimationClip::Key& key )
{
	const i32 modes = ( key.flags & AnimationClip::Key::kConstant ) != 0 ? AnimationClip::Key::kTangentTCB : AnimationClip::Key::kTangentAuto | AnimationClip::Key::kTangentTCB;
	key.flags       = ( key.flags & ~modes ) | AnimationClip::Key::kTangentUser;
}

// Note: In value per tick, flat at the ends and, when clamped, on a peak or a dip
double GetAutoSlope( const std::vector<AnimationClip::Key>& keys, u64 index )
{
	if( index == 0 || index + 1 >= keys.size() )
		return 0.0;

	const AnimationClip::Key& previous = keys[index - 1];
	const AnimationClip::Key& key      = keys[index];
	const AnimationClip::Key& next     = keys[index + 1];
	if( ( key.flags & AnimationClip::Key::kTangentClamp ) != 0 && ( key.value - previous.value ) * ( next.value - key.value ) <= 0.0f )
		return 0.0;

	return static_cast<double>( next.value - previous.value ) / static_cast<double>( next.time - previous.time );
}
} // namespace

float AnimationClip::Curve::Sample( i64 time ) const
{
	if( keys.empty() )
		return defaultValue;
	if( time <= keys.front().time )
		return keys.front().value;
	if( time >= keys.back().time )
		return keys.back().value;

	const auto nextIt = std::upper_bound( keys.begin(), keys.end(), time, []( i64 value, const AnimationClip::Key& key ) { return value < key.time; } );
	const u64  index  = static_cast<u64>( nextIt - keys.begin() ) - 1;

	const AnimationClip::Key& key  = keys[index];
	const AnimationClip::Key& next = keys[index + 1];
	const double              span = static_cast<double>( next.time - key.time );
	const double              s    = static_cast<double>( time - key.time ) / span;

	if( ( key.flags & AnimationClip::Key::kConstant ) != 0 )
		return ( key.flags & AnimationClip::Key::kConstantNext ) != 0 ? next.value : key.value;

	if( ( key.flags & AnimationClip::Key::kCubic ) == 0 )
		return static_cast<float>( key.value + ( next.value - key.value ) * s );

	double leaving  = 0.0;
	double arriving = 0.0;
	if( ( key.flags & AnimationClip::Key::kTangentUser ) != 0 )
	{
		leaving  = key.data[0] / static_cast<double>( AnimationClip::kTicksPerSecond );
		arriving = key.data[1] / static_cast<double>( AnimationClip::kTicksPerSecond );
	}
	else
	{
		leaving  = GetAutoSlope( keys, index );
		arriving = GetAutoSlope( keys, index + 1 );
	}

	// Note: A Hermite curve from key to next with those slopes
	const double s2 = s * s;
	const double s3 = s2 * s;
	return static_cast<float>( ( 2.0 * s3 - 3.0 * s2 + 1.0 ) * key.value + ( s3 - 2.0 * s2 + s ) * span * leaving + ( -2.0 * s3 + 3.0 * s2 ) * next.value + ( s3 - s2 ) * span * arriving );
}

double AnimationClip::Curve::GetArrivingSlope( u64 index ) const
{
	if( index >= keys.size() )
		return 0.0;

	if( index > 0 && ( keys[index - 1].flags & AnimationClip::Key::kTangentUser ) != 0 )
		return keys[index - 1].data[1];

	return GetAutoSlope( keys, index ) * static_cast<double>( AnimationClip::kTicksPerSecond );
}

double AnimationClip::Curve::GetLeavingSlope( u64 index ) const
{
	if( index >= keys.size() )
		return 0.0;

	if( ( keys[index].flags & AnimationClip::Key::kTangentUser ) != 0 )
		return keys[index].data[0];

	return GetAutoSlope( keys, index ) * static_cast<double>( AnimationClip::kTicksPerSecond );
}

void AnimationClip::Curve::SetSlopes( u64 index, double arriving, double leaving )
{
	if( index >= keys.size() )
		return;

	// Note: Read before anything changes
	const double previousLeaving = index > 0 ? GetLeavingSlope( index - 1 ) : 0.0;
	const double nextArriving    = index + 1 < keys.size() ? GetArrivingSlope( index + 1 ) : 0.0;
	if( index > 0 )
	{
		AnimationClip::Key& previous = keys[index - 1];
		SetUserTangent( previous );
		previous.data[0] = static_cast<float>( previousLeaving );
		previous.data[1] = static_cast<float>( arriving );
	}

	AnimationClip::Key& key = keys[index];
	SetUserTangent( key );
	key.data[0] = static_cast<float>( leaving );
	key.data[1] = static_cast<float>( nextArriving );
}

void AnimationClip::Curve::SetAutoSlopes( u64 index )
{
	if( index >= keys.size() )
		return;

	AnimationClip::Key& key = keys[index];
	key.flags               = key.flags & ~( AnimationClip::Key::kTangentTCB | AnimationClip::Key::kTangentUser | AnimationClip::Key::kTangentBreak );
	if( ( key.flags & AnimationClip::Key::kConstant ) == 0 )
	{
		key.flags |= AnimationClip::Key::kTangentAuto;
	}
	if( index > 0 && ( keys[index - 1].flags & AnimationClip::Key::kTangentUser ) != 0 )
	{
		keys[index - 1].data[1] = static_cast<float>( GetAutoSlope( keys, index ) * static_cast<double>( AnimationClip::kTicksPerSecond ) );
	}
}

i32 AnimationClip::Curve::GetInterpolation( u64 index ) const
{
	if( index >= keys.size() )
		return AnimationClip::Key::kCubic;

	const i32 flags = keys[index].flags;
	return ( flags & AnimationClip::Key::kConstant ) != 0 ? AnimationClip::Key::kConstant : ( ( flags & AnimationClip::Key::kCubic ) != 0 ? AnimationClip::Key::kCubic : AnimationClip::Key::kLinear );
}

void AnimationClip::Curve::SetInterpolation( u64 index, i32 interpolation )
{
	if( index >= keys.size() )
		return;

	// Note: kConstantNext and kTangentAuto share a bit, so a constant key drops it to hold its own value
	i32& flags = keys[index].flags;
	flags      = ( flags & ~AnimationClip::Key::kInterpolation ) | interpolation;
	if( interpolation == AnimationClip::Key::kConstant )
	{
		flags &= ~AnimationClip::Key::kConstantNext;
	}
	else if( interpolation == AnimationClip::Key::kCubic && ( flags & AnimationClip::Key::kTangentUser ) == 0 )
	{
		flags |= AnimationClip::Key::kTangentAuto;
	}
}

bool AnimationClip::Curve::MoveKey( u64 index, i64 time, float value )
{
	if( index >= keys.size() )
		return false;

	if( index > 0 )
	{
		time = std::max( time, keys[index - 1].time + 1 );
	}
	if( index + 1 < keys.size() )
	{
		time = std::min( time, keys[index + 1].time - 1 );
	}
	keys[index].time  = time;
	keys[index].value = value;
	return true;
}

u64 AnimationClip::Curve::InsertKey( i64 time )
{
	const auto nextIt = std::lower_bound( keys.begin(), keys.end(), time, []( const AnimationClip::Key& key, i64 value ) { return key.time < value; } );
	const u64  index  = static_cast<u64>( nextIt - keys.begin() );
	if( nextIt != keys.end() && nextIt->time == time )
		return index;

	AnimationClip::Key key{ time, Sample( time ), AnimationClip::Key::kCubic | AnimationClip::Key::kTangentAuto };
	if( index == 0 || index == keys.size() )
	{
		if( !keys.empty() )
		{
			key.flags = keys[index == 0 ? 0 : index - 1].flags;
			key.data  = keys[index == 0 ? 0 : index - 1].data;
		}
		keys.insert( keys.begin() + static_cast<i64>( index ), key );
		return index;
	}

	// Note: Auto slopes depend on the keys around, so both neighbours keep theirs as their own first, keeping the shape
	const i64    step  = std::max<i64>( ( keys[index].time - keys[index - 1].time ) / 1000, 1 );
	const double slope = static_cast<double>( Sample( time + step ) - Sample( time - step ) ) / ( 2.0 * static_cast<double>( step ) ) * static_cast<double>( AnimationClip::kTicksPerSecond );
	SetSlopes( index - 1, GetArrivingSlope( index - 1 ), GetLeavingSlope( index - 1 ) );
	SetSlopes( index, GetArrivingSlope( index ), GetLeavingSlope( index ) );

	AnimationClip::Key& previous = keys[index - 1];
	key.flags                    = previous.flags & ~AnimationClip::Key::kTangentBreak;
	key.data                     = { static_cast<float>( slope ), previous.data[1], previous.data[2], previous.data[3] };
	previous.data[1]             = static_cast<float>( slope );
	keys.insert( keys.begin() + static_cast<i64>( index ), key );
	return index;
}
Vec3 AnimationClip::Channel::Sample( i64 time ) const
{
	const float defaults[3] = { defaultValue.x, defaultValue.y, defaultValue.z };
	float       values[3]   = {};
	for( int i = 0; i < 3; ++i )
	{
		values[i] = curves[i].has_value() ? curves[i]->Sample( time ) : defaults[i];
	}
	return Vec3( values[0], values[1], values[2] );
}

Matrix44 TransformParts::ToMatrix44() const
{
	return MakeTranslation( translation ) * MakeTranslation( rotationOffset ) * MakeTranslation( rotationPivot ) * MakeEulerRotation( preRotation, 0 ) * MakeEulerRotation( rotation, rotationOrder ) * MakeEulerRotation( postRotation, 0 ).Inverse() * MakeTranslation( -rotationPivot ) * MakeTranslation( scalingOffset ) * MakeTranslation( scalingPivot ) * MakeScale( scaling ) * MakeTranslation( -scalingPivot );
}

void TransformParts::SetFromTransform( const Transform& transform )
{
	// Note: Pre * R * Post^-1 = the transform's rotation
	const Matrix44 rotationMatrix = Transform( Vec3::V_Zero, transform.rotation, Vec3::V_One ).ToMatrix44();
	rotation                      = GetEulerDegrees( MakeEulerRotation( preRotation, 0 ).Inverse() * rotationMatrix * MakeEulerRotation( postRotation, 0 ), rotationOrder );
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

Vec3 TransformParts::GetEulerDegrees( const Matrix44& rotation, int order )
{
	// Note: The matrix is Rk * Rj * Ri, odd shuffles of XYZ flip the signs
	const int*  axes = GetOrderAxes( order );
	const int   i    = axes[0];
	const int   j    = axes[1];
	const int   k    = axes[2];
	const float sign = ( j == ( i + 1 ) % 3 ) ? 1.0f : -1.0f;

	const float sinMiddle = Clamp( -sign * GetElement( rotation, k, i ), -1.0f, 1.0f );
	float       first     = 0.0f;
	float       last      = 0.0f;
	if( fabsf( sinMiddle ) < 0.99999f )
	{
		first = atan2f( sign * GetElement( rotation, k, j ), GetElement( rotation, k, k ) );
		last  = atan2f( sign * GetElement( rotation, j, i ), GetElement( rotation, i, i ) );
	}
	else
	{
		last = atan2f( -sign * GetElement( rotation, i, j ), GetElement( rotation, j, j ) );
	}

	float angles[3] = {};
	angles[i]       = ToDegrees( first );
	angles[j]       = ToDegrees( asinf( sinMiddle ) );
	angles[k]       = ToDegrees( last );
	return Vec3( angles[0], angles[1], angles[2] );
}

Matrix44 TransformParts::MakeEulerRotation( const Vec3& degrees, int order )
{
	const int*  axes      = GetOrderAxes( order );
	const float angles[3] = { degrees.x, degrees.y, degrees.z };

	Matrix44 matrix;
	for( int i = 0; i < 3; ++i )
	{
		matrix = MakeAxisRotation( axes[i], angles[axes[i]] ) * matrix;
	}
	return matrix;
}

const AnimationClip* AnimationLibrary::FindClip( std::string_view name ) const
{
	for( const AnimationClip& clip : clips )
	{
		if( clip.name == name )
			return &clip;
	}
	return nullptr;
}

void AnimationLibrary::Sample( const AnimationClip* clip, double seconds, const SkeletonData& skeletonData, Skeleton& skeleton ) const
{
	skeleton.ResetLocals( skeletonData );
	if( clip == nullptr )
		return;

	// Note: A bone's curves each change one part, the rest of its parts stay as read
	const u64                   boneCount = Min<u64>( skeletonData.GetBoneCount(), boneParts.size() );
	std::vector<TransformParts> posed( boneParts.begin(), boneParts.begin() + boneCount );
	std::vector<bool>           bAnimated( boneCount, false );
	const i64                   time = clip->GetTime( seconds );
	for( const AnimationClip::Layer& layer : clip->layers )
	{
		for( const AnimationClip::Channel& channel : layer.channels )
		{
			if( channel.node >= boneCount )
				continue;

			posed[channel.node].SetPart( channel.property, channel.Sample( time ) );
			bAnimated[channel.node] = true;
		}
	}

	for( u32 bone = 0; bone < boneCount; ++bone )
	{
		if( bAnimated[bone] )
		{
			skeleton.SetLocalTransform( bone, Transform::FromMatrix44( posed[bone].ToMatrix44() ) );
		}
	}
}
