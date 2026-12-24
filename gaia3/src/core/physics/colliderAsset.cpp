#include "colliderAsset.h"

#include <core/math/mathHelpers.h>
#include <core/system/log.h>
#include <core/utils/containers.h>

#include <json/json.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <math.h>
#include <utility>

RTTI_DEFINE_RESOURCE( ColliderAsset,
                      RTTI_RESOURCE_FOLDER( "colliders" ),
                      RTTI_RESOURCE_EXTENSIONS( ".collider" ) )

namespace
{
// Note: Version 1 only had a list of shapes, called pieces
constexpr u32 kVersion = 2;

// Note: In the order of JointType
const std::vector<std::string> kJointNames = { "Ball", "Hinge", "Spring" };

// Note: The types that a ColliderShape can have
const std::vector<std::pair<std::string, ColliderType>> kShapeNames = {
    { "Hull", ColliderType::Hull },
    { "Sphere", ColliderType::Sphere },
    { "Box", ColliderType::Box },
    { "Capsule", ColliderType::Capsule },
    { "Cylinder", ColliderType::Cylinder },
};

Json::Value MakeNumbers( const std::vector<float>& numbers )
{
	Json::Value array( Json::arrayValue );
	for( const float number : numbers )
	{
		array.append( number );
	}
	return array;
}

Json::Value MakeVec3( const Vec3& v )
{
	return MakeNumbers( { v.x, v.y, v.z } );
}

Json::Value MakeQuat( const Quat& q )
{
	return MakeNumbers( { q.x, q.y, q.z, q.w } );
}

// Note: These leave the output as it was when the value is missing
bool ReadNumber( const Json::Value& value, float& outNumber )
{
	if( value.isNull() )
		return true;
	if( !value.isNumeric() )
		return false;

	outNumber = value.asFloat();
	return true;
}

bool ReadVec3( const Json::Value& value, Vec3& outVector )
{
	if( value.isNull() )
		return true;

	return value.isArray() && value.size() == 3 && ReadNumber( value[0], outVector.x ) && ReadNumber( value[1], outVector.y ) && ReadNumber( value[2], outVector.z );
}

bool ReadQuat( const Json::Value& value, Quat& outRotation )
{
	constexpr float kTolerance = 1e-3f;
	if( value.isNull() )
		return true;

	return value.isArray() && value.size() == 4 && ReadNumber( value[0], outRotation.x ) && ReadNumber( value[1], outRotation.y ) && ReadNumber( value[2], outRotation.z ) && ReadNumber( value[3], outRotation.w ) && fabsf( outRotation.LengthSq() - 1.0f ) < kTolerance;
}

bool ReadText( const Json::Value& value, std::string& outText )
{
	if( value.isNull() )
		return true;
	if( !value.isString() )
		return false;

	outText = value.asString();
	return true;
}

Json::Value MakeArray( const std::vector<Vec3>& points )
{
	Json::Value array( Json::arrayValue );
	for( const Vec3& point : points )
	{
		Json::Value& coordinates = array.append( Json::Value( Json::arrayValue ) );
		for( int axis = 0; axis < 3; ++axis )
		{
			coordinates.append( point[axis] );
		}
	}
	return array;
}

bool ReadPoints( const Json::Value& array, std::vector<Vec3>& outPoints )
{
	if( !array.isArray() )
		return false;

	for( const Json::Value& coordinates : array )
	{
		if( !coordinates.isArray() || coordinates.size() != 3 || !coordinates[0].isNumeric() || !coordinates[1].isNumeric() || !coordinates[2].isNumeric() )
			return false;

		outPoints.push_back( Vec3( coordinates[0].asFloat(), coordinates[1].asFloat(), coordinates[2].asFloat() ) );
	}
	return true;
}

bool ReadFaces( const Json::Value& array, std::vector<std::vector<u32>>& outFaces )
{
	if( !array.isArray() )
		return false;

	for( const Json::Value& face : array )
	{
		if( !face.isArray() )
			return false;

		std::vector<u32>& corners = outFaces.emplace_back();
		for( const Json::Value& corner : face )
		{
			if( !corner.isUInt() )
				return false;

			corners.push_back( corner.asUInt() );
		}
	}
	return true;
}

void AddHull( const ColliderShape& shape, Json::Value& outValue )
{
	Json::Value faces( Json::arrayValue );
	for( u32 face = 0; face < shape.hull.GetMesh().GetFaceCount(); ++face )
	{
		Json::Value& corners = faces.append( Json::Value( Json::arrayValue ) );
		for( const u32 corner : shape.hull.GetMesh().GetFaceCorners( face ) )
		{
			corners.append( corner );
		}
	}

	Json::Value cuts( Json::arrayValue );
	for( const ColliderCut& cut : shape.Editor_settings.cuts )
	{
		Json::Value& value = cuts.append( Json::Value( Json::objectValue ) );
		value["side"]      = cut.side;
		value["depth"]     = cut.depth;
	}

	Json::Value meshes( Json::arrayValue );
	for( const std::string& mesh : shape.Editor_settings.meshes )
	{
		meshes.append( mesh );
	}

	Json::Value planes( Json::arrayValue );
	for( const Plane& plane : shape.Editor_settings.planes )
	{
		Json::Value& value = planes.append( MakeArray( { plane.normal } )[0] );
		value.append( plane.distance );
	}

	outValue["corners"]    = MakeArray( shape.hull.GetCorners() );
	outValue["faces"]      = std::move( faces );
	outValue["maxCorners"] = shape.Editor_settings.maxCorners;
	outValue["fit"]        = shape.Editor_settings.fit;
	outValue["pinned"]     = MakeArray( shape.Editor_settings.pinned );
	outValue["cuts"]       = std::move( cuts );
	outValue["meshes"]     = std::move( meshes );
	outValue["planes"]     = std::move( planes );
}

Json::Value MakeShape( const ColliderShape& shape )
{
	Json::Value value( Json::objectValue );
	for( const auto& [name, type] : kShapeNames )
	{
		if( type == shape.type )
		{
			value["type"] = name;
		}
	}
	if( shape.type == ColliderType::Hull )
	{
		AddHull( shape, value );
	}
	else
	{
		value["position"] = MakeVec3( shape.pose.position );
		value["rotation"] = MakeQuat( shape.pose.rotation );
		value["size"]     = MakeVec3( shape.size );
		value["radius"]   = shape.radius;
		value["height"]   = shape.height;
	}

	value["density"] = shape.density;
	if( shape.flags.has_value() )
	{
		rtti::Serialize( *shape.flags, value["flags"] );
	}
	return value;
}

Json::Value MakeBody( const ColliderBody& body )
{
	Json::Value value( Json::objectValue );
	value["label"] = body.Editor_label;
	if( body.bone != ColliderBody::kNoBone )
	{
		value["bone"] = body.bone;
	}
	if( !body.Editor_boneLabel.empty() )
	{
		value["boneLabel"] = body.Editor_boneLabel;
	}

	Json::Value& shapes = value["shapes"] = Json::Value( Json::arrayValue );
	for( const ColliderShape& shape : body.shapes )
	{
		shapes.append( MakeShape( shape ) );
	}
	return value;
}

Json::Value MakeJointValue( const ColliderJoint& joint )
{
	Json::Value value( Json::objectValue );
	value["type"]          = kJointNames[static_cast<u64>( joint.type )];
	value["first"]         = joint.first;
	value["second"]        = joint.second;
	value["position"]      = MakeVec3( joint.place.position );
	value["rotation"]      = MakeQuat( joint.place.rotation );
	value["friction"]      = joint.friction;
	value["bodiesCollide"] = joint.bBodiesCollide;
	if( joint.type == JointType::Ball )
	{
		value["cone"]   = joint.cone;
		value["middle"] = MakeQuat( joint.middle );
	}
	if( joint.type == JointType::Hinge )
	{
		value["motorSpeed"]  = joint.motorSpeed;
		value["motorTorque"] = joint.motorTorque;
	}
	if( joint.type != JointType::Spring )
	{
		value["lowest"]  = joint.lowest;
		value["highest"] = joint.highest;
		return value;
	}

	value["end"]       = MakeVec3( joint.end );
	value["length"]    = joint.length;
	value["frequency"] = joint.frequency;
	value["damping"]   = joint.damping;
	value["shortest"]  = joint.shortest;
	if( joint.longest < FLT_MAX )
	{
		value["longest"] = joint.longest;
	}
	return value;
}

// Note: Each plane is a normal and a distance
bool ReadPlanes( const Json::Value& array, std::vector<Plane>& outPlanes )
{
	if( !array.isArray() )
		return false;

	for( const Json::Value& value : array )
	{
		if( !value.isArray() || value.size() != 4 || !value[0].isNumeric() || !value[1].isNumeric() || !value[2].isNumeric() || !value[3].isNumeric() )
			return false;

		const Vec3 normal( value[0].asFloat(), value[1].asFloat(), value[2].asFloat() );
		if( fabsf( normal.Length() - 1.0f ) > 1e-3f )
			return false;

		// Note: Kept as written, as normalizing it again could change it a little
		Plane& plane   = outPlanes.emplace_back();
		plane.normal   = normal;
		plane.distance = value[3].asFloat();
	}
	return true;
}

// Note: A file from another program may have no settings, and then the default ones stay
bool ReadSettings( const Json::Value& value, ColliderSettings& outSettings )
{
	const Json::Value& maxCorners = value["maxCorners"];
	const Json::Value& fit        = value["fit"];
	const Json::Value& pinned     = value["pinned"];
	const Json::Value& cuts       = value["cuts"];
	const Json::Value& meshes     = value["meshes"];
	const Json::Value& planes     = value["planes"];
	if( !maxCorners.isNull() && !maxCorners.isUInt() )
		return false;
	if( !fit.isNull() && !fit.isNumeric() )
		return false;
	if( !pinned.isNull() && !ReadPoints( pinned, outSettings.pinned ) )
		return false;
	if( !cuts.isNull() && !cuts.isArray() )
		return false;
	if( !meshes.isNull() && !meshes.isArray() )
		return false;
	if( !planes.isNull() && !ReadPlanes( planes, outSettings.planes ) )
		return false;

	outSettings.maxCorners = maxCorners.isNull() ? outSettings.maxCorners : maxCorners.asUInt();
	outSettings.fit        = fit.isNull() ? outSettings.fit : Clamp( fit.asFloat(), 0.0f, 1.0f );
	for( const Json::Value& cut : cuts )
	{
		if( !cut.isObject() || !cut["side"].isUInt() || cut["side"].asUInt() >= ColliderCut::kSideCount || !cut["depth"].isNumeric() )
			return false;

		outSettings.cuts.push_back( ColliderCut{ cut["side"].asUInt(), cut["depth"].asFloat() } );
	}
	for( const Json::Value& mesh : meshes )
	{
		if( !mesh.isString() )
			return false;

		outSettings.meshes.push_back( mesh.asString() );
	}
	return true;
}

// Note: The density and the flags can both be missing
bool ReadPhysics( const Json::Value& value, ColliderShape& outShape )
{
	const Json::Value& density = value["density"];
	const Json::Value& flags   = value["flags"];
	if( !density.isNull() && ( !density.isNumeric() || density.asFloat() < 0.0f ) )
		return false;

	ReadNumber( density, outShape.density );
	return flags.isNull() || ( flags.isObject() && rtti::Deserialize( outShape.flags.emplace(), flags ) );
}

bool ReadHull( const Json::Value& value, ColliderShape& outShape )
{
	std::vector<Vec3>             corners;
	std::vector<std::vector<u32>> faces;
	if( !ReadPoints( value["corners"], corners ) || !ReadFaces( value["faces"], faces ) )
		return false;

	outShape.hull = ConvexHull::FromFaces( std::move( corners ), faces );
	return !outShape.hull.IsEmpty() && ReadSettings( value, outShape.Editor_settings );
}

bool ReadSizes( const Json::Value& value, ColliderShape& outShape )
{
	const bool bRead = ReadVec3( value["position"], outShape.pose.position ) && ReadQuat( value["rotation"], outShape.pose.rotation ) && ReadVec3( value["size"], outShape.size ) && ReadNumber( value["radius"], outShape.radius ) && ReadNumber( value["height"], outShape.height );
	return bRead && outShape.size.x > 0.0f && outShape.size.y > 0.0f && outShape.size.z > 0.0f && outShape.radius > 0.0f && outShape.height > 0.0f;
}

// Note: A shape without a type is a hull
bool ReadShape( const Json::Value& value, ColliderShape& outShape )
{
	std::string typeName = kShapeNames[0].first;
	if( !value.isObject() || !ReadText( value["type"], typeName ) )
		return false;

	for( const auto& [name, type] : kShapeNames )
	{
		if( name == typeName )
		{
			outShape.type    = type;
			const bool bRead = type == ColliderType::Hull ? ReadHull( value, outShape ) : ReadSizes( value, outShape );
			return bRead && ReadPhysics( value, outShape );
		}
	}
	return false;
}

bool ReadShapes( const Json::Value& array, u64 bodyIndex, std::vector<ColliderShape>& outShapes )
{
	if( !array.isArray() || array.empty() )
	{
		GAIA_ERROR( "Collider: body {} has no shapes", bodyIndex );
		return false;
	}
	for( const Json::Value& value : array )
	{
		if( !ReadShape( value, outShapes.emplace_back() ) )
		{
			GAIA_ERROR( "Collider: shape {} of body {} isn't a valid convex solid", outShapes.size() - 1, bodyIndex );
			return false;
		}
	}
	return true;
}

bool ReadBodies( const Json::Value& array, std::vector<ColliderBody>& outBodies )
{
	if( !array.isArray() || array.empty() )
	{
		GAIA_ERROR( "Collider: it has no bodies" );
		return false;
	}
	for( const Json::Value& value : array )
	{
		const u64          index = outBodies.size();
		ColliderBody&      body  = outBodies.emplace_back();
		const Json::Value& bone  = value.isObject() ? value["bone"] : value;
		if( !value.isObject() || !ReadText( value["label"], body.Editor_label ) || !ReadText( value["boneLabel"], body.Editor_boneLabel ) || ( !bone.isNull() && !bone.isUInt() ) )
		{
			GAIA_ERROR( "Collider: body {} isn't valid", index );
			return false;
		}
		body.bone = bone.isNull() ? ColliderBody::kNoBone : bone.asUInt();
		if( !ReadShapes( value["shapes"], index, body.shapes ) )
			return false;
	}
	return true;
}

bool ReadLimits( const Json::Value& value, ColliderJoint& outJoint )
{
	const bool bAngles = ReadNumber( value["cone"], outJoint.cone ) && ReadNumber( value["lowest"], outJoint.lowest ) && ReadNumber( value["highest"], outJoint.highest ) && ReadQuat( value["middle"], outJoint.middle );
	const bool bForces = ReadNumber( value["friction"], outJoint.friction ) && ReadNumber( value["motorSpeed"], outJoint.motorSpeed ) && ReadNumber( value["motorTorque"], outJoint.motorTorque );
	const bool bSpring = ReadVec3( value["end"], outJoint.end ) && ReadNumber( value["length"], outJoint.length ) && ReadNumber( value["frequency"], outJoint.frequency ) && ReadNumber( value["damping"], outJoint.damping ) && ReadNumber( value["shortest"], outJoint.shortest ) && ReadNumber( value["longest"], outJoint.longest );
	if( !bAngles || !bForces || !bSpring )
		return false;

	if( outJoint.cone < 0.0f || outJoint.cone > kPi || outJoint.lowest < -kPi || outJoint.lowest > outJoint.highest || outJoint.highest > kPi )
		return false;
	if( outJoint.friction < 0.0f || outJoint.motorTorque < 0.0f )
		return false;
	return outJoint.length >= 0.0f && outJoint.frequency >= 0.0f && outJoint.damping >= 0.0f && outJoint.shortest >= 0.0f && outJoint.shortest <= outJoint.longest;
}

bool ReadJoint( const Json::Value& value, ColliderJoint& outJoint )
{
	std::string typeName;
	if( !value.isObject() || !ReadText( value["type"], typeName ) || !Contains( kJointNames, typeName ) || !value["first"].isUInt() || !value["second"].isUInt() )
		return false;

	const Json::Value& bCollide = value["bodiesCollide"];
	if( !bCollide.isNull() && !bCollide.isBool() )
		return false;

	outJoint.type           = static_cast<JointType>( IndexOf( kJointNames, typeName ) );
	outJoint.first          = value["first"].asUInt();
	outJoint.second         = value["second"].asUInt();
	outJoint.bBodiesCollide = !bCollide.isNull() && bCollide.asBool();
	return ReadVec3( value["position"], outJoint.place.position ) && ReadQuat( value["rotation"], outJoint.place.rotation ) && ReadLimits( value, outJoint );
}

bool ReadJoints( const Json::Value& array, u64 bodyCount, std::vector<ColliderJoint>& outJoints )
{
	if( !array.isNull() && !array.isArray() )
		return false;

	for( const Json::Value& value : array )
	{
		const u64      index = outJoints.size();
		ColliderJoint& joint = outJoints.emplace_back();
		if( !ReadJoint( value, joint ) )
		{
			GAIA_ERROR( "Collider: joint {} isn't valid", index );
			return false;
		}
		if( joint.first >= bodyCount || joint.second >= bodyCount )
		{
			GAIA_ERROR( "Collider: joint {} is between the bodies {} and {}, and there are only {}", index, joint.first, joint.second, bodyCount );
			return false;
		}
		if( joint.first == joint.second )
		{
			GAIA_ERROR( "Collider: joint {} is from body {} to itself", index, joint.first );
			return false;
		}
	}
	return true;
}
} // namespace

ColliderAsset::ColliderAsset( std::string_view path, ResourceState state )
    : Resource( path, state )
{
}

bool ColliderAsset::ReadText( const std::string& text, ColliderData& outData )
{
	Json::Value                    json;
	Json::CharReaderBuilder        builder;
	const unique<Json::CharReader> reader( builder.newCharReader() );
	if( !reader->parse( text.data(), text.data() + text.size(), &json, nullptr ) || !json.isObject() || !json["version"].isUInt() )
	{
		GAIA_ERROR( "Collider: it isn't a .collider" );
		return false;
	}
	if( json["version"].asUInt() > kVersion )
	{
		GAIA_ERROR( "Collider: it has version {}, and the newest known is {}", json["version"].asUInt(), kVersion );
		return false;
	}

	ColliderData data;
	if( json.isMember( "pieces" ) )
	{
		if( !ReadShapes( json["pieces"], 0, data.bodies.emplace_back().shapes ) )
			return false;
	}
	else if( !ReadBodies( json["bodies"], data.bodies ) || !ReadJoints( json["joints"], data.bodies.size(), data.joints ) )
	{
		return false;
	}
	outData = std::move( data );
	return true;
}

bool ColliderAsset::ReadFile( std::string_view path, ColliderData& outData )
{
	std::ifstream file( std::filesystem::path( path ), std::ios::binary );
	return file.is_open() && ReadText( std::string( std::istreambuf_iterator<char>( file ), {} ), outData );
}

bool ColliderAsset::LoadInternal()
{
	if( !ReadFile( GetPath(), m_Data ) )
	{
		GAIA_ERROR( "ColliderAsset {}: {} isn't a valid collider", GetName(), GetPath() );
		return false;
	}
	return true;
}

bool ColliderAsset::UnloadInternal()
{
	m_Data = ColliderData();
	return true;
}

bool ColliderAsset::Editor_WriteFile( std::string_view path, const ColliderData& data )
{
	const std::filesystem::path filePath( path );
	std::error_code             error;
	std::filesystem::create_directories( filePath.parent_path(), error );

	std::ofstream file( filePath, std::ios::binary );
	file << Editor_WriteText( data );
	return file.good();
}

std::string ColliderAsset::Editor_WriteText( const ColliderData& data )
{
	Json::Value bodies( Json::arrayValue );
	for( const ColliderBody& body : data.bodies )
	{
		bodies.append( MakeBody( body ) );
	}

	Json::Value joints( Json::arrayValue );
	for( const ColliderJoint& joint : data.joints )
	{
		joints.append( MakeJointValue( joint ) );
	}

	Json::Value json( Json::objectValue );
	json["version"] = kVersion;
	json["bodies"]  = std::move( bodies );
	json["joints"]  = std::move( joints );

	// Note: Enough digits to read back exactly the same float
	Json::StreamWriterBuilder builder;
	builder["indentation"] = "\t";
	builder["precision"]   = 9;
	return Json::writeString( builder, json ) + "\n";
}

bool ColliderAsset::Editor_SaveAsInternal( std::string_view path )
{
	if( !Editor_WriteFile( path, m_Data ) )
	{
		GAIA_ERROR( "ColliderAsset {}: failed to write {}", GetName(), path );
		return false;
	}
	return true;
}
