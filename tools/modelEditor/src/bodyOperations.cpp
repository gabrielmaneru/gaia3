#include "bodyOperations.h"

#include "colliderOperations.h"

#include <core/math/conversions.h>
#include <core/math/geometry/polygon.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/utils/containers.h>

#include <algorithm>
#include <cfloat>
#include <utility>

namespace BodyOperations
{
namespace
{
// Note: A bound bone is where it was bound, as that is how the model is drawn at rest
Matrix44 GetRestMatrix( const ModelSource& source, u32 bone )
{
	const ModelSource::BoneDetails& details = source.bones[bone];
	return details.bBound ? source.skeleton.rootMatrix * details.bindMatrix : source.GetBoneMatrix( bone );
}

// Note: The bone itself when it is in the list, or else the nearest bone above it that is. kNoIndex when there is none
u32 FindNearest( const ModelSource& source, u32 bone, const std::vector<u32>& bones )
{
	for( u64 steps = 0; bone < source.GetBoneCount() && steps <= source.GetBoneCount(); ++steps )
	{
		if( Contains( bones, bone ) )
			return bone;

		bone = source.skeleton.bones[bone].parent;
	}
	return ModelSource::kNoIndex;
}

std::vector<u32> GetBodyBones( const ColliderData& data )
{
	std::vector<u32> bones;
	for( const ColliderBody& body : data.bodies )
	{
		bones.push_back( body.bone );
	}
	return bones;
}

// Note: The bone with the largest weight, or the bone of the mesh when it isn't skinned
u32 GetStrongestBone( const ModelSource::Mesh& mesh, u64 position )
{
	u32   strongest = mesh.bone;
	float most      = 0.0f;
	if( mesh.skin.IsEmpty() || position >= mesh.geometry.weights.size() )
		return strongest;

	for( const VertexWeight& weight : mesh.geometry.weights[position] )
	{
		if( weight.weight > most && weight.bone < mesh.skin.bones.size() )
		{
			strongest = mesh.skin.bones[weight.bone].bone;
			most      = weight.weight;
		}
	}
	return strongest;
}

// Note: For each bone, the positions that it moves the most, in the model's space
std::vector<std::vector<Vec3>> GetBonePoints( const ModelSource& source, const std::vector<u32>& bones )
{
	std::vector<std::vector<Vec3>> points( bones.size() );
	for( u32 i = 0; i < source.meshes.size(); ++i )
	{
		const ModelSource::Mesh& mesh   = source.meshes[i];
		const Matrix44           matrix = source.GetMeshMatrix( i );
		for( u64 position = 0; position < mesh.geometry.positions.size(); ++position )
		{
			const int owner = IndexOf( bones, FindNearest( source, GetStrongestBone( mesh, position ), bones ) );
			if( owner >= 0 )
			{
				points[owner].push_back( TransformPoint( matrix, mesh.geometry.positions[position] ) );
			}
		}
	}
	return points;
}

// Note: A capsule along the axis around most of the points, as a few far points would make a limb much thicker
ColliderShape MakeCapsule( const std::vector<Vec3>& points, const Vec3& axis )
{
	constexpr float kShareInside = 0.95f;

	const Vec3         center  = GetCentroid( points );
	float              lowest  = FLT_MAX;
	float              highest = -FLT_MAX;
	std::vector<float> distances;
	for( const Vec3& point : points )
	{
		const float along = ( point - center ).Dot( axis );
		lowest            = Min( lowest, along );
		highest           = Max( highest, along );
		distances.push_back( ( point - center - axis * Scalar( along ) ).Length() );
	}
	std::sort( distances.begin(), distances.end() );

	Vec3 right;
	Vec3 back;
	GetPerpendicularAxes( axis, right, back );
	Matrix33 axes;
	axes[0] = right;
	axes[1] = axis;
	axes[2] = back;

	ColliderShape capsule;
	capsule.type   = ColliderType::Capsule;
	capsule.radius = distances[static_cast<u64>( static_cast<float>( distances.size() - 1 ) * kShareInside )];
	capsule.height = Max( highest - lowest, capsule.radius * 2.0f );
	capsule.pose   = RigidTransform( center + axis * Scalar( ( lowest + highest ) * 0.5f ), GetQuatFromMatrix33( axes ) );
	return capsule;
}

// Note: Tries the axes of the bone, the direction to the middle of its points and the one to its child, and keeps the smallest capsule. A bone
// with several children, like a chest, isn't a limb that goes to one of them.
// Returns false when the points don't have any thickness
bool FitCapsule( const ModelSource& source, u32 bone, const std::vector<Vec3>& points, ColliderShape& outCapsule )
{
	constexpr float kMinSize = 1e-4f;
	if( points.empty() )
		return false;

	const Matrix44    rest = GetRestMatrix( source, bone );
	const Vec3        joint( rest.col[3] );
	std::vector<Vec3> directions = { Vec3( rest.col[0] ), Vec3( rest.col[1] ), Vec3( rest.col[2] ), GetCentroid( points ) - joint };
	std::vector<Vec3> toChildren;
	for( u32 child = 0; child < source.GetBoneCount(); ++child )
	{
		if( source.skeleton.bones[child].parent == bone )
		{
			toChildren.push_back( Vec3( GetRestMatrix( source, child ).col[3] ) - joint );
		}
	}
	if( toChildren.size() == 1 )
	{
		directions.push_back( toChildren[0] );
	}

	float least = FLT_MAX;
	for( const Vec3& direction : directions )
	{
		const ColliderShape capsule = MakeCapsule( points, NormalizeSafe( direction, Vec3::V_Up ) );
		const float         volume  = capsule.radius * capsule.radius * ( capsule.height - capsule.radius * 2.0f / 3.0f );
		if( capsule.radius > kMinSize && volume < least )
		{
			outCapsule = capsule;
			least      = volume;
		}
	}
	return least < FLT_MAX;
}

bool IsBetween( const ColliderJoint& joint, u32 a, u32 b )
{
	return ( joint.first == a && joint.second == b ) || ( joint.first == b && joint.second == a );
}
} // namespace

void DeleteBody( ColliderData& data, u32 body )
{
	data.bodies.erase( data.bodies.begin() + body );
	std::erase_if( data.joints, [body]( const ColliderJoint& joint ) { return joint.first == body || joint.second == body; } );
	for( ColliderJoint& joint : data.joints )
	{
		joint.first -= joint.first > body ? 1 : 0;
		joint.second -= joint.second > body ? 1 : 0;
	}
}

void MoveBody( ColliderData& data, u32 from, u32 to )
{
	ColliderBody moved = std::move( data.bodies[from] );
	data.bodies.erase( data.bodies.begin() + from );
	data.bodies.insert( data.bodies.begin() + to, std::move( moved ) );

	const auto getPlaceFn = [from, to]( u32 body ) {
		if( body == from )
			return to;

		const u32 without = body > from ? body - 1 : body;
		return without >= to ? without + 1 : without;
	};
	for( ColliderJoint& joint : data.joints )
	{
		joint.first  = getPlaceFn( joint.first );
		joint.second = getPlaceFn( joint.second );
	}
}

void DeleteShape( ColliderData& data, u32 body, u32 shape )
{
	std::vector<ColliderShape>& shapes = data.bodies[body].shapes;
	shapes.erase( shapes.begin() + shape );
	if( shapes.empty() )
	{
		DeleteBody( data, body );
	}
}

u32 MoveShape( ColliderData& data, u32 body, u32 shape, u32 toBody )
{
	if( body == toBody )
		return toBody;

	data.bodies[toBody].shapes.push_back( data.bodies[body].shapes[shape] );
	const bool bLast = data.bodies[body].shapes.size() == 1;
	DeleteShape( data, body, shape );
	return bLast && toBody > body ? toBody - 1 : toBody;
}

void SetBone( ColliderBody& body, const ModelSource& source, u32 bone )
{
	const bool bHas       = bone < source.GetBoneCount();
	body.bone             = bHas ? bone : ColliderBody::kNoBone;
	body.Editor_boneLabel = bHas ? source.skeleton.bones[bone].name : "";
}

std::vector<std::string> FindBones( ColliderData& data, const ModelSource& source )
{
	std::vector<std::string> missing;
	for( ColliderBody& body : data.bodies )
	{
		// Note: Two bones can have the same name, so the body keeps its bone while the name still matches
		const bool bSame = body.bone < source.GetBoneCount() && source.skeleton.bones[body.bone].name == body.Editor_boneLabel;
		if( bSame || body.Editor_boneLabel.empty() )
			continue;

		body.bone = source.FindBone( body.Editor_boneLabel );
		if( body.bone == ColliderBody::kNoBone )
		{
			missing.push_back( body.Editor_boneLabel );
		}
	}
	return missing;
}

std::vector<std::string> GetStrayMeshes( const ColliderBody& body, const ModelSource& source )
{
	std::vector<std::string> stray;
	if( body.bone == ColliderBody::kNoBone )
		return stray;

	for( const ColliderShape& shape : body.shapes )
	{
		for( const ModelSource::Mesh& mesh : source.meshes )
		{
			// Note: A skinned mesh follows its weights and not its bone, so it isn't a stray one
			const bool bMadeFrom = shape.type == ColliderType::Hull && Contains( shape.Editor_settings.meshes, mesh.name );
			if( bMadeFrom && mesh.skin.IsEmpty() && FindNearest( source, mesh.bone, { body.bone } ) == ModelSource::kNoIndex && !Contains( stray, mesh.name ) )
			{
				stray.push_back( mesh.name );
			}
		}
	}
	return stray;
}

u32 AddBodiesFromBones( ColliderData& data, const ModelSource& source, std::vector<u32> bones )
{
	// Note: Parents go first, so the first body is the one that the others hang from
	std::erase_if( bones, [&]( u32 bone ) { return bone >= source.GetBoneCount() || Contains( GetBodyBones( data ), bone ); } );
	SortUnique( bones );
	std::stable_sort( bones.begin(), bones.end(), [&source]( u32 a, u32 b ) { return GetDepth( source, a ) < GetDepth( source, b ); } );

	std::vector<u32>       owners = bones;
	const std::vector<u32> before = GetBodyBones( data );
	owners.insert( owners.end(), before.begin(), before.end() );
	const std::vector<std::vector<Vec3>> points = GetBonePoints( source, owners );

	u32 added = 0;
	for( u64 i = 0; i < bones.size(); ++i )
	{
		ColliderBody body;
		if( !FitCapsule( source, bones[i], points[i], body.shapes.emplace_back() ) )
			continue;

		SetBone( body, source, bones[i] );
		body.Editor_label = body.Editor_boneLabel;

		// Note: Saves the meshes that a hull would be made from, for when the shape is changed to one
		for( const ModelSource::Mesh& mesh : source.meshes )
		{
			if( mesh.skin.IsEmpty() && FindNearest( source, mesh.bone, owners ) == bones[i] )
			{
				body.shapes[0].Editor_settings.meshes.push_back( mesh.name );
			}
		}
		data.bodies.push_back( body );
		++added;
	}
	return added;
}

u32 AddJointsFromBones( ColliderData& data, const ModelSource& source )
{
	const std::vector<u32> bones = GetBodyBones( data );
	u32                    added = 0;
	for( u32 second = 0; second < data.bodies.size(); ++second )
	{
		const u32 bone  = bones[second];
		const u32 above = bone < source.GetBoneCount() ? source.skeleton.bones[bone].parent : ModelSource::kNoIndex;
		const int first = IndexOf( bones, FindNearest( source, above, bones ) );
		if( bone >= source.GetBoneCount() || above >= source.GetBoneCount() || first < 0 || bones[first] >= source.GetBoneCount() || static_cast<u32>( first ) == second )
			continue;

		const bool bJoined = std::any_of( data.joints.begin(), data.joints.end(), [&]( const ColliderJoint& joint ) { return IsBetween( joint, static_cast<u32>( first ), second ); } );
		if( !bJoined )
		{
			data.joints.push_back( MakeJointBetween( data, source, static_cast<u32>( first ), second ) );
			++added;
		}
	}
	return added;
}

ColliderJoint MakeJointBetween( const ColliderData& data, const ModelSource& source, u32 first, u32 second )
{
	// Note: Starts with a range that any limb can have
	constexpr float kCone     = 45.0f;
	constexpr float kTwist    = 30.0f;
	constexpr float kFriction = 1.0f;

	const ColliderBody& body   = data.bodies[second];
	const Vec3          middle = GetMiddle( body );
	const bool          bBone  = body.bone < source.GetBoneCount();
	const Vec3          place  = bBone ? Vec3( GetRestMatrix( source, body.bone ).col[3] ) : middle;

	// Note: The joint's Y goes up along the limb that hangs from it
	const Vec3 up   = NormalizeSafe( place - middle, Vec3::V_Up );
	const Vec3 side = Vec3::V_Right - up * Scalar( up.x );
	Vec3       right;
	Vec3       back;
	GetPerpendicularAxes( up, right, back );
	right = side.LengthSq() > 0.01f ? Normalize( side ) : right;
	Matrix33 axes;
	axes[0] = right;
	axes[1] = up;
	axes[2] = Cross( right, up );

	ColliderJoint joint;
	joint.first    = first;
	joint.second   = second;
	joint.place    = RigidTransform( place, GetQuatFromMatrix33( axes ) );
	joint.cone     = ToRadians( kCone );
	joint.lowest   = ToRadians( -kTwist );
	joint.highest  = ToRadians( kTwist );
	joint.friction = kFriction;
	joint.end      = middle;
	joint.length   = place.Distance( middle );
	return joint;
}

std::vector<u32> GetMovedBodies( const ColliderData& data, u32 joint )
{
	const u32        first = data.joints[joint].first;
	std::vector<u32> moved = { data.joints[joint].second };
	for( u64 i = 0; i < moved.size(); ++i )
	{
		for( const ColliderJoint& other : data.joints )
		{
			const u32 next = other.first == moved[i] ? other.second : other.first;
			if( ( other.first == moved[i] || other.second == moved[i] ) && next != first && !Contains( moved, next ) )
			{
				moved.push_back( next );
			}
		}
	}
	return moved;
}

u32 GetDepth( const ModelSource& source, u32 bone )
{
	u32 depth = 0;
	for( ; bone < source.GetBoneCount() && depth <= source.GetBoneCount(); ++depth )
	{
		bone = source.skeleton.bones[bone].parent;
	}
	return depth;
}

Vec3 GetMiddle( const ColliderBody& body )
{
	BoundingBox bounds;
	for( const ColliderShape& shape : body.shapes )
	{
		RigidTransform         pose;
		const unique<Collider> collider = MakeCollider( shape, Vec3::V_One, pose );
		bounds.Add( collider->GetBounds().Transformed( pose ) );
	}
	return body.shapes.empty() ? Vec3::V_Zero : bounds.GetCenter();
}

void Transform( ColliderData& data, const Matrix44& matrix )
{
	for( ColliderBody& body : data.bodies )
	{
		for( ColliderShape& shape : body.shapes )
		{
			ColliderOperations::Transform( shape, matrix );
		}
	}
	for( ColliderJoint& joint : data.joints )
	{
		joint.Editor_Transform( matrix );
	}
}
} // namespace BodyOperations
