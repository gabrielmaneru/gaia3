#include "skeletonAsset.h"

#include <core/system/log.h>
#include <core/utils/jsonText.h>

#include <format>
#include <utility>

RTTI_DEFINE_RESOURCE( SkeletonAsset,
                      RTTI_RESOURCE_FOLDER( "skeletons" ),
                      RTTI_RESOURCE_EXTENSIONS( ".skel" ) )

namespace
{
constexpr u32 kVersion = 1;

// Note: Whether the next bone can go under parent. The bones under another one go together, so it has to be the last one or be above it
bool CanBeParent( const SkeletonHierarchy& hierarchy, u32 parent )
{
	u32 above = static_cast<u32>( hierarchy.bones.size() ) - 1;
	while( above != SkeletonHierarchy::kNoBone && above != parent )
	{
		above = hierarchy.bones[above].parent;
	}
	return above == parent;
}

bool ReadBone( const Json::Value& value, SkeletonHierarchy& outHierarchy )
{
	const u64         number = outHierarchy.bones.size() + 1;
	const std::string owner  = std::format( "Skeleton: bone {}", number );
	if( !value.isObject() || !value["name"].isString() || value["name"].asString().empty() )
	{
		GAIA_ERROR( "{} has no name", owner );
		return false;
	}
	if( !JsonText::HasOnly( value, { "name", "parent" }, owner ) )
		return false;

	SkeletonHierarchy::Bone bone;
	bone.name = value["name"].asString();
	if( outHierarchy.FindBone( bone.name ) != SkeletonHierarchy::kNoBone )
	{
		GAIA_ERROR( "Skeleton: bone {} is repeated", bone.name );
		return false;
	}
	if( value.isMember( "parent" ) )
	{
		const std::string parent = value["parent"].isString() ? value["parent"].asString() : "";
		bone.parent              = outHierarchy.FindBone( parent );
		if( bone.parent == SkeletonHierarchy::kNoBone )
		{
			GAIA_ERROR( "Skeleton: bone {} is under \"{}\", which isn't a bone before it", bone.name, parent );
			return false;
		}
		if( !CanBeParent( outHierarchy, bone.parent ) )
		{
			GAIA_ERROR( "Skeleton: bone {} isn't next to the others under {}", bone.name, parent );
			return false;
		}
	}
	outHierarchy.bones.push_back( std::move( bone ) );
	return true;
}
} // namespace

u32 SkeletonHierarchy::FindBone( std::string_view name ) const
{
	for( u32 i = 0; i < bones.size(); ++i )
	{
		if( bones[i].name == name )
			return i;
	}
	return kNoBone;
}

std::string SkeletonHierarchy::FindDifference( const SkeletonHierarchy& other ) const
{
	constexpr const char* kNone = "none";
	for( const Bone& bone : bones )
	{
		const u32 otherBone = other.FindBone( bone.name );
		if( otherBone == kNoBone )
			return "it has no bone " + bone.name;

		// Note: Skips the ones that only the other has
		u32 above = other.bones[otherBone].parent;
		while( above < other.bones.size() && FindBone( other.bones[above].name ) == kNoBone )
		{
			above = other.bones[above].parent;
		}
		const std::string parent      = bone.parent < bones.size() ? bones[bone.parent].name : kNone;
		const std::string otherParent = above < other.bones.size() ? other.bones[above].name : kNone;
		if( parent != otherParent )
			return std::format( "its bone {} is under {} instead of {}", bone.name, otherParent, parent );
	}
	return "";
}

SkeletonAsset::SkeletonAsset( std::string_view path, ResourceState state )
    : Resource( path, state )
{
}

bool SkeletonAsset::ReadFile( std::string_view path, SkeletonHierarchy& outHierarchy )
{
	return ReadText( JsonText::ReadFile( path ), outHierarchy );
}

bool SkeletonAsset::ReadText( const std::string& text, SkeletonHierarchy& outHierarchy )
{
	Json::Value json;
	if( !JsonText::Parse( text, "Skeleton", json ) )
		return false;
	if( !json.isObject() || !json["version"].isUInt() || json["version"].asUInt() > kVersion )
	{
		GAIA_ERROR( "Skeleton: it isn't a .skel of version {} or older", kVersion );
		return false;
	}
	if( !JsonText::HasOnly( json, { "version", "bones" }, "Skeleton: the file" ) )
		return false;
	if( !json["bones"].isArray() || json["bones"].empty() )
	{
		GAIA_ERROR( "Skeleton: it has no bones" );
		return false;
	}

	SkeletonHierarchy hierarchy;
	for( const Json::Value& bone : json["bones"] )
	{
		if( !ReadBone( bone, hierarchy ) )
			return false;
	}
	outHierarchy = std::move( hierarchy );
	return true;
}

bool SkeletonAsset::LoadInternal()
{
	if( !ReadFile( GetPath(), m_Hierarchy ) )
	{
		GAIA_ERROR( "SkeletonAsset {}: {} isn't a valid skeleton", GetName(), GetPath() );
		return false;
	}
	return true;
}

bool SkeletonAsset::UnloadInternal()
{
	m_Hierarchy = SkeletonHierarchy();
	return true;
}

bool SkeletonAsset::Editor_WriteFile( std::string_view path, const SkeletonHierarchy& hierarchy )
{
	return JsonText::WriteFile( path, Editor_WriteText( hierarchy ) );
}

std::string SkeletonAsset::Editor_WriteText( const SkeletonHierarchy& hierarchy )
{
	std::vector<std::string> bones;
	for( const SkeletonHierarchy::Bone& bone : hierarchy.bones )
	{
		const std::string parent = bone.parent < hierarchy.bones.size() ? ", \"parent\": " + JsonText::Quote( hierarchy.bones[bone.parent].name ) : "";
		bones.push_back( "{ \"name\": " + JsonText::Quote( bone.name ) + parent + " }" );
	}
	return JsonText::MakeObject( { std::format( "\"version\": {}", kVersion ), "\"bones\": " + JsonText::MakeList( bones, 1 ) }, 0 ) + "\n";
}

bool SkeletonAsset::Editor_SaveAsInternal( std::string_view path )
{
	if( !Editor_WriteFile( path, m_Hierarchy ) )
	{
		GAIA_ERROR( "SkeletonAsset {}: failed to write {}", GetName(), path );
		return false;
	}
	return true;
}
