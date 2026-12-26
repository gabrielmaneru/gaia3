#include "clipDictionary.h"

#include <core/system/log.h>
#include <core/utils/containers.h>
#include <core/utils/jsonText.h>

#include <format>
#include <optional>
#include <utility>

RTTI_DEFINE_RESOURCE( ClipDictionary,
                      RTTI_RESOURCE_FOLDER( "clips" ),
                      RTTI_RESOURCE_EXTENSIONS( ".clips" ) )

namespace
{
constexpr u32 kVersion = 1;

// Note: In the order of AnimationClip::Target
const std::vector<std::string> kTargetNames = { "Position", "Rotation", "Scale" };

// Note: In the order of EulerOrder
const std::vector<std::string> kOrderNames = { "XYZ", "XZY", "YZX", "YXZ", "ZXY", "ZYX" };

const std::vector<std::string> kAxisNames = { "x", "y", "z" };

bool ReadName( const Json::Value& value, const std::string& owner, std::string& outName )
{
	outName = value.isString() ? value.asString() : "";
	if( outName.empty() )
	{
		GAIA_ERROR( "{} has no name", owner );
		return false;
	}
	return true;
}

// Note: One of the names, as its index. Without a value it stays as it was
bool ReadOption( const Json::Value& value, const std::vector<std::string>& names, const std::string& owner, const char* what, u64& outIndex )
{
	if( value.isNull() )
		return true;
	if( !value.isString() || !Contains( names, value.asString() ) )
	{
		GAIA_ERROR( "{}: its {} doesn't exist", owner, what );
		return false;
	}
	outIndex = IndexOf( names, value.asString() );
	return true;
}

// Note: Without a value it stays as it was
bool ReadNumber( const Json::Value& value, const std::string& owner, const char* what, float& outNumber )
{
	if( value.isNull() )
		return true;
	if( !value.isNumeric() )
	{
		GAIA_ERROR( "{} has a {} that isn't a number", owner, what );
		return false;
	}
	outNumber = value.asFloat();
	return true;
}

// Note: Its time, value and flags, and then the data that isn't 0
bool ReadKey( const Json::Value& value, AnimationClip::Key& outKey )
{
	constexpr u32 kFirstData = 3;
	if( !value.isArray() || value.size() < kFirstData || value.size() > kFirstData + outKey.data.size() )
		return false;
	if( !value[0].isInt64() || !value[1].isNumeric() || !value[2].isInt() )
		return false;

	outKey.time  = value[0].asInt64();
	outKey.value = value[1].asFloat();
	outKey.flags = value[2].asInt();
	for( u32 i = kFirstData; i < value.size(); ++i )
	{
		if( !value[i].isNumeric() )
			return false;

		outKey.data[i - kFirstData] = value[i].asFloat();
	}
	return true;
}

bool ReadCurve( const Json::Value& value, const std::string& owner, AnimationClip::Curve& outCurve )
{
	if( !value.isObject() || !value["keys"].isArray() )
	{
		GAIA_ERROR( "{} has no keys", owner );
		return false;
	}
	if( !JsonText::HasOnly( value, { "default", "keys" }, owner ) || !ReadNumber( value["default"], owner, "default", outCurve.defaultValue ) )
		return false;

	for( const Json::Value& keyValue : value["keys"] )
	{
		AnimationClip::Key key;
		if( !ReadKey( keyValue, key ) )
		{
			GAIA_ERROR( "{}: key {} isn't valid", owner, outCurve.keys.size() + 1 );
			return false;
		}
		if( !outCurve.keys.empty() && key.time <= outCurve.keys.back().time )
		{
			GAIA_ERROR( "{}: key {} isn't after the one before it", owner, outCurve.keys.size() + 1 );
			return false;
		}
		outCurve.keys.push_back( key );
	}
	return true;
}

bool ReadDefaults( const Json::Value& value, const std::string& owner, Vec3& outDefaults )
{
	if( value.isNull() )
		return true;
	if( !value.isArray() || value.size() != 3 || !value[0].isNumeric() || !value[1].isNumeric() || !value[2].isNumeric() )
	{
		GAIA_ERROR( "{} has a default that isn't three numbers", owner );
		return false;
	}
	outDefaults = Vec3( value[0].asFloat(), value[1].asFloat(), value[2].asFloat() );
	return true;
}

bool ReadChannel( const Json::Value& value, const std::string& owner, std::vector<std::string>& bones, AnimationClip::Channel& outChannel )
{
	if( !value.isObject() || !value["bone"].isString() || !value["target"].isString() )
	{
		GAIA_ERROR( "{} needs a bone and a target", owner );
		return false;
	}

	u64 target = 0;
	u64 order  = static_cast<u64>( outChannel.rotationOrder );
	if( !JsonText::HasOnly( value, { "bone", "target", "order", "default", "x", "y", "z" }, owner ) || !ReadOption( value["target"], kTargetNames, owner, "target", target ) )
		return false;
	if( !ReadOption( value["order"], kOrderNames, owner, "order", order ) || !ReadDefaults( value["default"], owner, outChannel.defaultValue ) )
		return false;

	const std::string bone = value["bone"].asString();
	if( !Contains( bones, bone ) )
	{
		bones.push_back( bone );
	}
	outChannel.bone          = static_cast<u32>( IndexOf( bones, bone ) );
	outChannel.target        = static_cast<AnimationClip::Target>( target );
	outChannel.rotationOrder = static_cast<EulerOrder>( order );
	for( u32 axis = 0; axis < 3; ++axis )
	{
		const Json::Value& curve = value[kAxisNames[axis]];
		if( !curve.isNull() && !ReadCurve( curve, owner + ", " + kAxisNames[axis] + ",", outChannel.curves[axis].emplace() ) )
			return false;
	}
	return true;
}

bool ReadLayers( const Json::Value& array, const std::string& owner, std::vector<std::string>& bones, std::vector<AnimationClip::Layer>& outLayers )
{
	if( !array.isNull() && !array.isArray() )
	{
		GAIA_ERROR( "{} has layers that aren't a list", owner );
		return false;
	}
	for( const Json::Value& value : array )
	{
		AnimationClip::Layer& layer      = outLayers.emplace_back();
		const std::string     layerOwner = std::format( "{}, layer {},", owner, outLayers.size() );
		if( !value.isObject() || !value["name"].isString() || !value["channels"].isArray() )
		{
			GAIA_ERROR( "{} needs a name and channels", layerOwner );
			return false;
		}
		if( !JsonText::HasOnly( value, { "name", "channels" }, layerOwner ) )
			return false;

		layer.name = value["name"].asString();
		for( const Json::Value& channel : value["channels"] )
		{
			const std::string channelOwner = std::format( "{} channel {}", layerOwner, layer.channels.size() + 1 );
			if( !ReadChannel( channel, channelOwner, bones, layer.channels.emplace_back() ) )
				return false;
		}
	}
	return true;
}

bool ReadMarks( const Json::Value& array, const std::string& owner, std::vector<AnimationClip::Mark>& outMarks )
{
	if( !array.isNull() && !array.isArray() )
	{
		GAIA_ERROR( "{} has marks that aren't a list", owner );
		return false;
	}
	for( const Json::Value& value : array )
	{
		AnimationClip::Mark& mark      = outMarks.emplace_back();
		const std::string    markOwner = std::format( "{}, mark {}", owner, outMarks.size() );
		if( !value.isObject() || !value["time"].isInt64() )
		{
			GAIA_ERROR( "{} has no time", markOwner );
			return false;
		}
		if( !JsonText::HasOnly( value, { "name", "time" }, markOwner ) || !ReadName( value["name"], markOwner, mark.name ) )
			return false;

		mark.time = value["time"].asInt64();
	}
	return true;
}

bool ReadClip( const Json::Value& value, ClipDictionaryData& outData )
{
	AnimationClip clip;
	std::string   owner = std::format( "Clip dictionary: clip {}", outData.library.clips.size() + 1 );
	if( !value.isObject() )
	{
		GAIA_ERROR( "{} isn't valid", owner );
		return false;
	}
	if( !ReadName( value["name"], owner, clip.name ) )
		return false;

	owner = "Clip dictionary: clip " + clip.name;
	if( outData.library.FindClip( clip.name ) != nullptr )
	{
		GAIA_ERROR( "{} is repeated", owner );
		return false;
	}
	if( !JsonText::HasOnly( value, { "name", "start", "stop", "groundSpeed", "marks", "layers" }, owner ) )
		return false;
	if( !value["start"].isInt64() || !value["stop"].isInt64() || value["stop"].asInt64() < value["start"].asInt64() )
	{
		GAIA_ERROR( "{} needs a start, and a stop that isn't before it", owner );
		return false;
	}

	clip.start = value["start"].asInt64();
	clip.stop  = value["stop"].asInt64();
	if( !ReadNumber( value["groundSpeed"], owner, "groundSpeed", clip.groundSpeed ) || !ReadMarks( value["marks"], owner, clip.marks ) || !ReadLayers( value["layers"], owner, outData.bones, clip.layers ) )
		return false;

	outData.library.clips.push_back( std::move( clip ) );
	return true;
}

// Note: With the fewest digits that read back as the same float. JSON doesn't keep the sign of -0, so it is written as 0
std::string MakeNumber( float number )
{
	return std::format( "{}", number == 0.0f ? 0.0f : number );
}

std::string MakeKey( const AnimationClip::Key& key )
{
	u64 dataCount = key.data.size();
	while( dataCount > 0 && key.data[dataCount - 1] == 0.0f )
	{
		--dataCount;
	}

	std::string text = std::format( "[ {}, {}, {}", key.time, MakeNumber( key.value ), key.flags );
	for( u64 i = 0; i < dataCount; ++i )
	{
		text += ", " + MakeNumber( key.data[i] );
	}
	return text + " ]";
}

std::string MakeCurve( const AnimationClip::Curve& curve, u32 depth )
{
	std::vector<std::string> keys;
	for( const AnimationClip::Key& key : curve.keys )
	{
		keys.push_back( MakeKey( key ) );
	}

	std::vector<std::string> members;
	if( curve.defaultValue != 0.0f )
	{
		members.push_back( "\"default\": " + MakeNumber( curve.defaultValue ) );
	}
	members.push_back( "\"keys\": " + JsonText::MakeList( keys, depth + 1 ) );
	return JsonText::MakeObject( members, depth );
}

std::string MakeChannel( const AnimationClip::Channel& channel, const std::string& bone, u32 depth )
{
	std::vector<std::string> members = { "\"bone\": " + JsonText::Quote( bone ), "\"target\": " + JsonText::Quote( kTargetNames[static_cast<u64>( channel.target )] ) };
	if( channel.rotationOrder != EulerOrder::XYZ )
	{
		members.push_back( "\"order\": " + JsonText::Quote( kOrderNames[static_cast<u64>( channel.rotationOrder )] ) );
	}
	if( channel.defaultValue != Vec3::V_Zero )
	{
		members.push_back( std::format( "\"default\": [ {}, {}, {} ]", MakeNumber( channel.defaultValue.x ), MakeNumber( channel.defaultValue.y ), MakeNumber( channel.defaultValue.z ) ) );
	}
	for( u32 axis = 0; axis < 3; ++axis )
	{
		if( channel.curves[axis].has_value() )
		{
			members.push_back( JsonText::Quote( kAxisNames[axis] ) + ": " + MakeCurve( *channel.curves[axis], depth + 1 ) );
		}
	}
	return JsonText::MakeObject( members, depth );
}

std::string MakeLayer( const AnimationClip::Layer& layer, const std::vector<std::string>& bones, u32 depth )
{
	std::vector<std::string> channels;
	for( const AnimationClip::Channel& channel : layer.channels )
	{
		if( channel.bone < bones.size() )
		{
			channels.push_back( MakeChannel( channel, bones[channel.bone], depth + 2 ) );
		}
	}
	return JsonText::MakeObject( { "\"name\": " + JsonText::Quote( layer.name ), "\"channels\": " + JsonText::MakeList( channels, depth + 1 ) }, depth );
}

std::string MakeClip( const AnimationClip& clip, const std::vector<std::string>& bones, u32 depth )
{
	std::vector<std::string> members = { "\"name\": " + JsonText::Quote( clip.name ), std::format( "\"start\": {}", clip.start ), std::format( "\"stop\": {}", clip.stop ) };
	if( clip.groundSpeed != 0.0f )
	{
		members.push_back( "\"groundSpeed\": " + MakeNumber( clip.groundSpeed ) );
	}
	if( !clip.marks.empty() )
	{
		std::vector<std::string> marks;
		for( const AnimationClip::Mark& mark : clip.marks )
		{
			marks.push_back( std::format( "{{ \"name\": {}, \"time\": {} }}", JsonText::Quote( mark.name ), mark.time ) );
		}
		members.push_back( "\"marks\": " + JsonText::MakeList( marks, depth + 1 ) );
	}

	std::vector<std::string> layers;
	for( const AnimationClip::Layer& layer : clip.layers )
	{
		layers.push_back( MakeLayer( layer, bones, depth + 2 ) );
	}
	members.push_back( "\"layers\": " + JsonText::MakeList( layers, depth + 1 ) );
	return JsonText::MakeObject( members, depth );
}
} // namespace

void ClipDictionaryData::UseBonesOf( const SkeletonHierarchy& hierarchy )
{
	std::vector<u32> newBones;
	for( const std::string& bone : bones )
	{
		newBones.push_back( hierarchy.FindBone( bone ) );
	}

	std::vector<std::string> missing;

	for( AnimationClip& clip : library.clips )
	{
		for( AnimationClip::Layer& layer : clip.layers )
		{
			for( AnimationClip::Channel& channel : layer.channels )
			{
				const u32 bone = channel.bone;
				channel.bone   = bone < newBones.size() ? newBones[bone] : AnimationClip::Channel::kNoBone;
				if( bone < bones.size() && channel.bone == AnimationClip::Channel::kNoBone && !Contains( missing, bones[bone] ) )
				{
					missing.push_back( bones[bone] );
				}
			}
			std::erase_if( layer.channels, []( const AnimationClip::Channel& channel ) { return channel.bone == AnimationClip::Channel::kNoBone; } );
		}
	}

	for( const std::string& bone : missing )
	{
		GAIA_WARN( "Clip dictionary: it moves the bone {}, which the skeleton {} doesn't have", bone, skeleton );
	}

	bones.clear();
	for( const SkeletonHierarchy::Bone& bone : hierarchy.bones )
	{
		bones.push_back( bone.name );
	}
}

ClipDictionary::ClipDictionary( std::string_view path, ResourceState state )
    : Resource( path, state )
{
}

bool ClipDictionary::ReadFile( std::string_view path, ClipDictionaryData& outData )
{
	return ReadText( JsonText::ReadFile( path ), outData );
}

bool ClipDictionary::ReadText( const std::string& text, ClipDictionaryData& outData )
{
	Json::Value json;
	if( !JsonText::Parse( text, "Clip dictionary", json ) )
		return false;
	if( !json.isObject() || !json["version"].isUInt() || json["version"].asUInt() > kVersion )
	{
		GAIA_ERROR( "Clip dictionary: it isn't a .clips of version {} or older", kVersion );
		return false;
	}
	if( !JsonText::HasOnly( json, { "version", "skeleton", "frameRate", "clips" }, "Clip dictionary: the file" ) )
		return false;
	if( !json["skeleton"].isString() || json["skeleton"].asString().empty() )
	{
		GAIA_ERROR( "Clip dictionary: it doesn't say its skeleton" );
		return false;
	}
	if( !json["frameRate"].isNumeric() || json["frameRate"].asDouble() <= 0.0 )
	{
		GAIA_ERROR( "Clip dictionary: its frameRate isn't a number above 0" );
		return false;
	}
	if( !json["clips"].isArray() )
	{
		GAIA_ERROR( "Clip dictionary: its clips aren't a list" );
		return false;
	}

	ClipDictionaryData data;
	data.skeleton          = json["skeleton"].asString();
	data.library.frameRate = json["frameRate"].asDouble();
	for( const Json::Value& clip : json["clips"] )
	{
		if( !ReadClip( clip, data ) )
			return false;
	}
	outData = std::move( data );
	return true;
}

void ClipDictionary::Build( ClipDictionaryData data )
{
	m_Data = std::move( data );
	m_Skeleton.SetName( m_Data.skeleton );
}

bool ClipDictionary::LoadInternal()
{
	ClipDictionaryData data;
	if( !ReadFile( GetPath(), data ) )
	{
		GAIA_ERROR( "ClipDictionary {}: {} isn't a valid clip dictionary", GetName(), GetPath() );
		return false;
	}
	Build( std::move( data ) );
	return true;
}

bool ClipDictionary::UnloadInternal()
{
	m_Data = ClipDictionaryData();
	m_Skeleton.SetName( "" );
	return true;
}

bool ClipDictionary::Editor_WriteFile( std::string_view path, const ClipDictionaryData& data )
{
	return JsonText::WriteFile( path, Editor_WriteText( data ) );
}

std::string ClipDictionary::Editor_WriteText( const ClipDictionaryData& data )
{
	std::vector<std::string> clips;
	for( const AnimationClip& clip : data.library.clips )
	{
		clips.push_back( MakeClip( clip, data.bones, 2 ) );
	}
	return JsonText::MakeObject( { std::format( "\"version\": {}", kVersion ), "\"skeleton\": " + JsonText::Quote( data.skeleton ), std::format( "\"frameRate\": {}", data.library.frameRate ), "\"clips\": " + JsonText::MakeList( clips, 1 ) }, 0 ) + "\n";
}

bool ClipDictionary::Editor_SaveAsInternal( std::string_view path )
{
	if( !Editor_WriteFile( path, m_Data ) )
	{
		GAIA_ERROR( "ClipDictionary {}: failed to write {}", GetName(), path );
		return false;
	}
	return true;
}

void ClipDictionary::GetReferences( std::vector<ResourceRefBase*>& outReferences )
{
	outReferences.push_back( &m_Skeleton );
}

bool ClipDictionary::LinkInternal()
{
	if( m_Skeleton.GetPointer() == nullptr )
	{
		GAIA_ERROR( "ClipDictionary {}: its skeleton {} is not available", GetName(), m_Skeleton.GetName() );
		return false;
	}
	m_Data.UseBonesOf( m_Skeleton.GetPointer()->GetHierarchy() );
	return true;
}
