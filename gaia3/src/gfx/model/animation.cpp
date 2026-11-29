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

// Note: A turn around one axis, 0 for X, 1 for Y and 2 for Z, in degrees
Matrix44 MakeAxisRotation( int axis, float degrees )
{
	const float c = cosf( ToRadians( degrees ) );
	const float s = sinf( ToRadians( degrees ) );
	const int   a = ( axis + 1 ) % 3;
	const int   b = ( axis + 2 ) % 3;

	// Note: Columns are stored one after the other, so this is the value in column a, row b
	Matrix44 matrix;
	( &matrix.col[a].x )[a] = c;
	( &matrix.col[a].x )[b] = s;
	( &matrix.col[b].x )[a] = -s;
	( &matrix.col[b].x )[b] = c;
	return matrix;
}

// Note: The value in a row and column, columns are stored one after the other
float GetElement( const Matrix44& matrix, int row, int column )
{
	return ( &matrix.col[column].x )[row];
}

// Note: Which axis each of an FBX rotation order turns around, first to last
const int* GetOrderAxes( int order )
{
	static constexpr int kAxesByOrder[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 2, 0 }, { 1, 0, 2 }, { 2, 0, 1 }, { 2, 1, 0 } };
	return kAxesByOrder[order >= 0 && order < 6 ? order : 0];
}

// Note: Makes a key a user tangent key. A constant key keeps the bit kTangentAuto shares with kConstantNext
void SetUserTangent( AnimationKey& key )
{
	const i32 modes = ( key.flags & AnimationKey::kConstant ) != 0 ? AnimationKey::kTangentTCB : AnimationKey::kTangentAuto | AnimationKey::kTangentTCB;
	key.flags       = ( key.flags & ~modes ) | AnimationKey::kTangentUser;
}

// Note: The slope a cubic key leaves or arrives with, in value per tick, when the file doesn't store it: the line
// through the keys either side, flat at the first and last key, and flat on a peak or a dip when the key is clamped
double GetAutoSlope( const std::vector<AnimationKey>& keys, u64 index )
{
	if( index == 0 || index + 1 >= keys.size() )
		return 0.0;

	const AnimationKey& previous = keys[index - 1];
	const AnimationKey& key      = keys[index];
	const AnimationKey& next     = keys[index + 1];
	if( ( key.flags & AnimationKey::kTangentClamp ) != 0 && ( key.value - previous.value ) * ( next.value - key.value ) <= 0.0f )
		return 0.0;

	return static_cast<double>( next.value - previous.value ) / static_cast<double>( next.time - previous.time );
}

void SetPart( TransformParts& parts, const std::string& property, const Vec3& value )
{
	if( property == "Lcl Translation" )
	{
		parts.translation = value;
	}
	else if( property == "Lcl Rotation" )
	{
		parts.rotation = value;
	}
	else if( property == "Lcl Scaling" )
	{
		parts.scaling = value;
	}
}
} // namespace

float AnimationCurve::Sample( i64 time ) const
{
	if( keys.empty() )
		return defaultValue;
	if( time <= keys.front().time )
		return keys.front().value;
	if( time >= keys.back().time )
		return keys.back().value;

	// Note: The key the time is after, there is always one more after it here
	const auto nextIt = std::upper_bound( keys.begin(), keys.end(), time, []( i64 value, const AnimationKey& key ) { return value < key.time; } );
	const u64  index  = static_cast<u64>( nextIt - keys.begin() ) - 1;

	const AnimationKey& key  = keys[index];
	const AnimationKey& next = keys[index + 1];
	const double        span = static_cast<double>( next.time - key.time );
	const double        s    = static_cast<double>( time - key.time ) / span;

	if( ( key.flags & AnimationKey::kConstant ) != 0 )
		return ( key.flags & AnimationKey::kConstantNext ) != 0 ? next.value : key.value;

	if( ( key.flags & AnimationKey::kCubic ) == 0 )
		return static_cast<float>( key.value + ( next.value - key.value ) * s );

	double leaving  = 0.0;
	double arriving = 0.0;
	if( ( key.flags & AnimationKey::kTangentUser ) != 0 )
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

double AnimationCurve::GetArrivingSlope( u64 index ) const
{
	if( index >= keys.size() )
		return 0.0;

	if( index > 0 && ( keys[index - 1].flags & AnimationKey::kTangentUser ) != 0 )
		return keys[index - 1].data[1];

	return GetAutoSlope( keys, index ) * static_cast<double>( AnimationClip::kTicksPerSecond );
}

double AnimationCurve::GetLeavingSlope( u64 index ) const
{
	if( index >= keys.size() )
		return 0.0;

	if( ( keys[index].flags & AnimationKey::kTangentUser ) != 0 )
		return keys[index].data[0];

	return GetAutoSlope( keys, index ) * static_cast<double>( AnimationClip::kTicksPerSecond );
}

void AnimationCurve::SetSlopes( u64 index, double arriving, double leaving )
{
	if( index >= keys.size() )
		return;

	// Note: The slopes either side that must stay, read before anything changes
	const double previousLeaving = index > 0 ? GetLeavingSlope( index - 1 ) : 0.0;
	const double nextArriving    = index + 1 < keys.size() ? GetArrivingSlope( index + 1 ) : 0.0;
	if( index > 0 )
	{
		AnimationKey& previous = keys[index - 1];
		SetUserTangent( previous );
		previous.data[0] = static_cast<float>( previousLeaving );
		previous.data[1] = static_cast<float>( arriving );
	}

	AnimationKey& key = keys[index];
	SetUserTangent( key );
	key.data[0]       = static_cast<float>( leaving );
	key.data[1]       = static_cast<float>( nextArriving );
}

void AnimationCurve::SetAutoSlopes( u64 index )
{
	if( index >= keys.size() )
		return;

	AnimationKey& key = keys[index];
	key.flags         = key.flags & ~( AnimationKey::kTangentTCB | AnimationKey::kTangentUser | AnimationKey::kTangentBreak );
	if( ( key.flags & AnimationKey::kConstant ) == 0 )
	{
		key.flags |= AnimationKey::kTangentAuto;
	}
	if( index > 0 && ( keys[index - 1].flags & AnimationKey::kTangentUser ) != 0 )
	{
		keys[index - 1].data[1] = static_cast<float>( GetAutoSlope( keys, index ) * static_cast<double>( AnimationClip::kTicksPerSecond ) );
	}
}

i32 AnimationCurve::GetInterpolation( u64 index ) const
{
	if( index >= keys.size() )
		return AnimationKey::kCubic;

	const i32 flags = keys[index].flags;
	return ( flags & AnimationKey::kConstant ) != 0 ? AnimationKey::kConstant : ( ( flags & AnimationKey::kCubic ) != 0 ? AnimationKey::kCubic : AnimationKey::kLinear );
}

void AnimationCurve::SetInterpolation( u64 index, i32 interpolation )
{
	if( index >= keys.size() )
		return;

	// Note: kConstantNext and kTangentAuto share a bit, so a constant key drops it to hold its own value
	i32& flags = keys[index].flags;
	flags      = ( flags & ~AnimationKey::kInterpolation ) | interpolation;
	if( interpolation == AnimationKey::kConstant )
	{
		flags &= ~AnimationKey::kConstantNext;
	}
	else if( interpolation == AnimationKey::kCubic && ( flags & AnimationKey::kTangentUser ) == 0 )
	{
		flags |= AnimationKey::kTangentAuto;
	}
}

bool AnimationCurve::MoveKey( u64 index, i64 time, float value )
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

u64 AnimationCurve::InsertKey( i64 time )
{
	const auto nextIt = std::lower_bound( keys.begin(), keys.end(), time, []( const AnimationKey& key, i64 value ) { return key.time < value; } );
	const u64  index  = static_cast<u64>( nextIt - keys.begin() );
	if( nextIt != keys.end() && nextIt->time == time )
		return index;

	AnimationKey key{ time, Sample( time ), AnimationKey::kCubic | AnimationKey::kTangentAuto };
	if( index == 0 || index == keys.size() )
	{
		// Note: Before or after every key, it takes its neighbour's interpolation
		if( !keys.empty() )
		{
			key.flags = keys[index == 0 ? 0 : index - 1].flags;
			key.data  = keys[index == 0 ? 0 : index - 1].data;
		}
		keys.insert( keys.begin() + static_cast<i64>( index ), key );
		return index;
	}

	// Note: Inside a span the key takes the span's slope there. Worked out slopes depend on the keys around, so the two
	// keys either side keep the ones they have as their own first, then cutting the cubic in two keeps its shape
	const i64    step  = std::max<i64>( ( keys[index].time - keys[index - 1].time ) / 1000, 1 );
	const double slope = static_cast<double>( Sample( time + step ) - Sample( time - step ) ) / ( 2.0 * static_cast<double>( step ) ) * static_cast<double>( AnimationClip::kTicksPerSecond );
	SetSlopes( index - 1, GetArrivingSlope( index - 1 ), GetLeavingSlope( index - 1 ) );
	SetSlopes( index, GetArrivingSlope( index ), GetLeavingSlope( index ) );

	AnimationKey& previous = keys[index - 1];
	key.flags              = previous.flags & ~AnimationKey::kTangentBreak;
	key.data               = { static_cast<float>( slope ), previous.data[1], previous.data[2], previous.data[3] };
	previous.data[1]       = static_cast<float>( slope );
	keys.insert( keys.begin() + static_cast<i64>( index ), key );
	return index;
}
Vec3 AnimationChannel::Sample( i64 time ) const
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
	return MakeTranslation( translation ) * MakeTranslation( rotationOffset ) * MakeTranslation( rotationPivot ) * MakeEulerRotation( preRotation, 0 ) *
	       MakeEulerRotation( rotation, rotationOrder ) * MakeEulerRotation( postRotation, 0 ).Inverse() * MakeTranslation( -rotationPivot ) *
	       MakeTranslation( scalingOffset ) * MakeTranslation( scalingPivot ) * MakeScale( scaling ) * MakeTranslation( -scalingPivot );
}

void TransformParts::SetFromTransform( const Transform& transform )
{
	// Note: The rotation between the pre and post rotations, Pre * R * Post^-1 = the transform's rotation
	const Matrix44 rotationMatrix = Transform( Vec3::V_Zero, transform.rotation, Vec3::V_One ).ToMatrix44();
	rotation                      = GetEulerDegrees( MakeEulerRotation( preRotation, 0 ).Inverse() * rotationMatrix * MakeEulerRotation( postRotation, 0 ), rotationOrder );
	scaling                       = transform.scale;

	// Note: Translation is added last of all, so it is whatever is left between where the rest puts the origin and
	// where the transform does
	translation = Vec3::V_Zero;
	translation = transform.position - Vec3( ToMatrix44().col[3] );
}

Vec3 TransformParts::GetEulerDegrees( const Matrix44& rotation, int order )
{
	// Note: The matrix is Rk * Rj * Ri, turning around i first. Orders that are an odd shuffle of XYZ flip the signs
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

const AnimationClip* ModelSkeleton::FindClip( std::string_view name ) const
{
	for( const AnimationClip& clip : clips )
	{
		if( clip.name == name )
			return &clip;
	}
	return nullptr;
}

void ModelSkeleton::EvaluateNodes( const AnimationClip* clip, double seconds, std::vector<Matrix44>& outModelMatrices ) const
{
	std::vector<Matrix44> locals( nodes.size() );
	for( u64 i = 0; i < nodes.size(); ++i )
	{
		locals[i] = nodes[i].restMatrix;
	}

	if( clip != nullptr )
	{
		// Note: Each animated node's parts are changed by its channels first, then made into its matrix once
		std::vector<std::optional<TransformParts>> posed( nodes.size() );
		const i64                                  time = clip->GetTime( seconds );
		for( const AnimationLayer& layer : clip->layers )
		{
			for( const AnimationChannel& channel : layer.channels )
			{
				if( channel.node >= nodes.size() || !nodes[channel.node].parts.has_value() )
					continue;

				std::optional<TransformParts>& parts = posed[channel.node];
				if( !parts.has_value() )
				{
					parts = nodes[channel.node].parts;
				}
				SetPart( *parts, channel.property, channel.Sample( time ) );
			}
		}

		for( u64 i = 0; i < nodes.size(); ++i )
		{
			if( posed[i].has_value() )
			{
				locals[i] = posed[i]->ToMatrix44();
			}
		}
	}

	// Note: Parents before children, whatever their order. The step limit stops a broken parent loop
	outModelMatrices.assign( nodes.size(), Matrix44() );
	std::vector<bool> bDone( nodes.size(), false );
	for( u64 i = 0; i < nodes.size(); ++i )
	{
		std::vector<u32> chain;
		u32              node = static_cast<u32>( i );
		while( node < nodes.size() && !bDone[node] && chain.size() <= nodes.size() )
		{
			chain.push_back( node );
			node = nodes[node].parent;
		}

		Matrix44 parent = node < nodes.size() && bDone[node] ? outModelMatrices[node] : fileToModel;
		for( auto it = chain.rbegin(); it != chain.rend(); ++it )
		{
			if( bDone[*it] )
				continue;

			outModelMatrices[*it] = parent * locals[*it];
			bDone[*it]            = true;
			parent                = outModelMatrices[*it];
		}
	}
}

void ModelSkeleton::BuildPalette( const std::vector<Matrix44>& modelMatrices, std::vector<Matrix44>& outPalette ) const
{
	outPalette.resize( palette.size() );
	for( u64 i = 0; i < palette.size(); ++i )
	{
		const PaletteEntry& entry = palette[i];
		outPalette[i]             = entry.node < modelMatrices.size() ? modelMatrices[entry.node] * entry.offset : Matrix44();
	}
}
