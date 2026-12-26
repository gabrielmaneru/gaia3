#include "gmodelFile.h"

#include <core/model/formats/fbxFile.h>
#include <core/model/formats/mtlFile.h>
#include <core/physics/colliderAsset.h>
#include <core/system/log.h>

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

RTTI_DEFINE_RESOURCE( GModel,
                      RTTI_RESOURCE_FOLDER( "models" ),
                      RTTI_RESOURCE_EXTENSIONS( ".gmodel" ) )

namespace
{
constexpr const char* kNodeName = "ModelEditor";
constexpr i32         kVersion  = 1;

FbxNode MakeNode( std::string_view name, std::vector<FbxProperty> properties, std::vector<FbxNode> children = {} )
{
	FbxNode node;
	node.name                = std::string( name );
	node.properties          = std::move( properties );
	node.children            = std::move( children );
	node.bEndsWithNullRecord = !node.children.empty();
	return node;
}

i64 GetInteger( const FbxNode& node, u64 index )
{
	return index < node.properties.size() ? node.properties[index].integer : 0;
}

double GetNumber( const FbxNode& node, u64 index )
{
	return index < node.properties.size() ? node.properties[index].number : 0.0;
}
} // namespace

bool GModelFile::Save( std::string_view path, const EditableModelSource& source )
{
	std::vector<FbxNode> children = { MakeNode( "Materials", { FbxProperty::MakeString( MtlFile::WriteText( source.materials ) ) } ) };

	std::vector<FbxProperty> libraries;
	for( const std::string& library : source.materialLibraries )
	{
		libraries.push_back( FbxProperty::MakeString( library ) );
	}
	children.push_back( MakeNode( "MaterialLibraries", std::move( libraries ) ) );

	std::vector<FbxProperty> stillBones;
	for( u64 bone = 0; bone < source.bones.size(); ++bone )
	{
		if( !source.bones[bone].Editor_bDeform )
		{
			stillBones.push_back( FbxProperty::MakeInt32( static_cast<i32>( bone ) ) );
		}
	}
	children.push_back( MakeNode( "NoDeform", std::move( stillBones ) ) );

	for( u64 meshIndex = 0; meshIndex < source.meshes.size(); ++meshIndex )
	{
		const EditableModelSource::MeshState& state = source.meshStates[meshIndex];
		const PrimitiveParameters&            p     = state.primitive;
		children.push_back( MakeNode( "Mesh", { FbxProperty::MakeInt32( static_cast<i32>( source.meshes[meshIndex].bone ) ), FbxProperty::MakeInt32( state.bHidden ? 1 : 0 ), FbxProperty::MakeInt32( static_cast<i32>( p.shape ) ), FbxProperty::MakeDouble( p.size.x ), FbxProperty::MakeDouble( p.size.y ), FbxProperty::MakeDouble( p.size.z ), FbxProperty::MakeDouble( p.radius ), FbxProperty::MakeDouble( p.depth ), FbxProperty::MakeInt32( static_cast<i32>( p.segments ) ), FbxProperty::MakeInt32( static_cast<i32>( p.rings ) ), FbxProperty::MakeDouble( p.topScale.x ), FbxProperty::MakeDouble( p.topScale.y ) } ) );
	}

	if( !source.collider.IsEmpty() )
	{
		children.push_back( MakeNode( "Collider", { FbxProperty::MakeString( ColliderAsset::Editor_WriteText( source.collider ) ) } ) );
	}

	if( !source.clipsName.empty() )
	{
		children.push_back( MakeNode( "Clips", { FbxProperty::MakeString( source.clipsName ) } ) );
	}

	ModelSource withoutClips = source;
	withoutClips.animationLib.clips.clear();
	FbxDocument document = FbxFile::ToDocument( withoutClips );
	document.nodes.push_back( MakeNode( kNodeName, { FbxProperty::MakeInt32( kVersion ) }, std::move( children ) ) );
	return document.Write( path );
}

bool GModelFile::Load( std::string_view path, EditableModelSource& outSource )
{
	FbxDocument document;
	if( !FbxDocument::Read( path, document ) )
		return false;

	// Note: Taken out of the document first, so the rest is read like any FBX file
	const auto editorIt = std::find_if( document.nodes.begin(), document.nodes.end(), []( const FbxNode& node ) { return node.name == kNodeName; } );
	if( editorIt == document.nodes.end() || GetInteger( *editorIt, 0 ) != kVersion )
	{
		GAIA_ERROR( "Model Editor: {} isn't a .gmodel file of version {}", path, kVersion );
		return false;
	}
	const FbxNode editor = *editorIt;
	document.nodes.erase( editorIt );

	ModelSource loaded;
	if( !FbxFile::FromDocument( document, loaded, path ) )
		return false;

	EditableModelSource source( std::move( loaded ) );
	source.materials.clear();
	source.materialLibraries.clear();
	for( const FbxNode& child : editor.children )
	{
		if( child.name == "Materials" && !child.properties.empty() && !MtlFile::ReadText( child.properties[0].bytes, source.materials, path ) )
			return false;

		if( child.name == "MaterialLibraries" )
		{
			for( const FbxProperty& library : child.properties )
			{
				source.materialLibraries.push_back( library.bytes );
			}
		}

		if( child.name == "NoDeform" )
		{
			for( const FbxProperty& bone : child.properties )
			{
				if( static_cast<u64>( bone.integer ) < source.bones.size() )
				{
					source.bones[static_cast<u64>( bone.integer )].Editor_bDeform = false;
				}
			}
		}

		if( child.name == "Clips" && !child.properties.empty() )
		{
			source.clipsName = child.properties[0].bytes;
		}

		if( child.name == "Collider" && ( child.properties.empty() || !ColliderAsset::ReadText( child.properties[0].bytes, source.collider ) ) )
		{
			GAIA_WARN( "Model Editor: the collider in {} isn't valid, so it is left out", path );
		}

		if( child.name != "Mesh" )
			continue;

		const u32 bone = static_cast<u32>( GetInteger( child, 0 ) );
		for( u64 meshIndex = 0; meshIndex < source.meshes.size(); ++meshIndex )
		{
			if( source.meshes[meshIndex].bone != bone )
				continue;

			EditableModelSource::MeshState& state = source.meshStates[meshIndex];
			PrimitiveParameters&            p     = state.primitive;
			state.bHidden                         = GetInteger( child, 1 ) != 0;
			p.shape                               = static_cast<PrimitiveShape>( GetInteger( child, 2 ) );
			p.size                                = Vec3( static_cast<float>( GetNumber( child, 3 ) ), static_cast<float>( GetNumber( child, 4 ) ), static_cast<float>( GetNumber( child, 5 ) ) );
			p.radius                              = static_cast<float>( GetNumber( child, 6 ) );
			p.depth                               = static_cast<float>( GetNumber( child, 7 ) );
			p.segments                            = static_cast<u32>( GetInteger( child, 8 ) );
			p.rings                               = static_cast<u32>( GetInteger( child, 9 ) );
			if( child.properties.size() >= 12 )
			{
				p.topScale = Vec2( static_cast<float>( GetNumber( child, 10 ) ), static_cast<float>( GetNumber( child, 11 ) ) );
			}
		}
	}

	// Note: What the editor saved has the indices of the file, so this goes last
	source.SortBones();
	outSource = std::move( source );
	return true;
}
