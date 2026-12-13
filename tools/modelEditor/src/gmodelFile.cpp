#include "gmodelFile.h"

#include <core/log.h>
#include <gfx/material.h>
#include <gfx/model/utils/fbxFile.h>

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

bool GModelFile::Save( std::string_view path, const EditableModelAsset& asset )
{
	std::vector<FbxNode> children = { MakeNode( "Materials", { FbxProperty::MakeString( Material::ToMtl( asset.materials ) ) } ) };

	std::vector<FbxProperty> libraries;
	for( const std::string& library : asset.materialLibraries )
	{
		libraries.push_back( FbxProperty::MakeString( library ) );
	}
	children.push_back( MakeNode( "MaterialLibraries", std::move( libraries ) ) );

	std::vector<FbxProperty> stillBones;
	for( u64 bone = 0; bone < asset.bones.size(); ++bone )
	{
		if( !asset.bones[bone].bDeform )
		{
			stillBones.push_back( FbxProperty::MakeInt32( static_cast<i32>( bone ) ) );
		}
	}
	children.push_back( MakeNode( "NoDeform", std::move( stillBones ) ) );

	for( u64 meshIndex = 0; meshIndex < asset.meshes.size(); ++meshIndex )
	{
		const EditableModelAsset::MeshState& state = asset.meshStates[meshIndex];
		const PrimitiveParameters&           p     = state.primitive;
		children.push_back( MakeNode( "Mesh", { FbxProperty::MakeInt32( static_cast<i32>( asset.meshes[meshIndex].bone ) ),
		                                        FbxProperty::MakeInt32( state.bHidden ? 1 : 0 ),
		                                        FbxProperty::MakeInt32( static_cast<i32>( p.shape ) ),
		                                        FbxProperty::MakeDouble( p.size.x ),
		                                        FbxProperty::MakeDouble( p.size.y ),
		                                        FbxProperty::MakeDouble( p.size.z ),
		                                        FbxProperty::MakeDouble( p.radius ),
		                                        FbxProperty::MakeDouble( p.depth ),
		                                        FbxProperty::MakeInt32( static_cast<i32>( p.segments ) ),
		                                        FbxProperty::MakeInt32( static_cast<i32>( p.rings ) ) } ) );
	}

	if( !asset.collider.empty() )
	{
		children.push_back( MakeNode( "Collider", { FbxProperty::MakeString( ColliderAsset::WriteText( asset.collider ) ) } ) );
	}

	FbxDocument document = FbxFile::ToDocument( asset );
	document.nodes.push_back( MakeNode( kNodeName, { FbxProperty::MakeInt32( kVersion ) }, std::move( children ) ) );
	return document.Write( path );
}

bool GModelFile::Load( std::string_view path, EditableModelAsset& outAsset )
{
	FbxDocument document;
	if( !FbxDocument::Read( path, document ) )
		return false;

	// Note: Taken out first, so the FBX part reads as any other FBX file
	const auto editorIt = std::find_if( document.nodes.begin(), document.nodes.end(), []( const FbxNode& node ) { return node.name == kNodeName; } );
	if( editorIt == document.nodes.end() || GetInteger( *editorIt, 0 ) != kVersion )
	{
		GAIA_ERROR( "Model Editor: {} isn't a .gmodel file of version {}", path, kVersion );
		return false;
	}
	const FbxNode editor = *editorIt;
	document.nodes.erase( editorIt );

	ModelAsset loaded;
	if( !FbxFile::FromDocument( document, loaded, path ) )
		return false;

	EditableModelAsset asset( std::move( loaded ) );
	asset.materials.clear();
	asset.materialLibraries.clear();
	for( const FbxNode& child : editor.children )
	{
		if( child.name == "Materials" && !child.properties.empty() && !Material::ParseMtl( child.properties[0].bytes, asset.materials, path ) )
			return false;

		if( child.name == "MaterialLibraries" )
		{
			for( const FbxProperty& library : child.properties )
			{
				asset.materialLibraries.push_back( library.bytes );
			}
		}

		if( child.name == "NoDeform" )
		{
			for( const FbxProperty& bone : child.properties )
			{
				if( static_cast<u64>( bone.integer ) < asset.bones.size() )
				{
					asset.bones[static_cast<u64>( bone.integer )].bDeform = false;
				}
			}
		}

		if( child.name == "Collider" && ( child.properties.empty() || !ColliderAsset::ReadText( child.properties[0].bytes, asset.collider ) ) )
		{
			GAIA_WARN( "Model Editor: the collider in {} isn't valid, so it is left out", path );
		}

		if( child.name != "Mesh" )
			continue;

		const u32 bone = static_cast<u32>( GetInteger( child, 0 ) );
		for( u64 meshIndex = 0; meshIndex < asset.meshes.size(); ++meshIndex )
		{
			if( asset.meshes[meshIndex].bone != bone )
				continue;

			EditableModelAsset::MeshState& state = asset.meshStates[meshIndex];
			PrimitiveParameters&           p     = state.primitive;
			state.bHidden                        = GetInteger( child, 1 ) != 0;
			p.shape                              = static_cast<PrimitiveShape>( GetInteger( child, 2 ) );
			p.size                               = Vec3( static_cast<float>( GetNumber( child, 3 ) ), static_cast<float>( GetNumber( child, 4 ) ), static_cast<float>( GetNumber( child, 5 ) ) );
			p.radius                             = static_cast<float>( GetNumber( child, 6 ) );
			p.depth                              = static_cast<float>( GetNumber( child, 7 ) );
			p.segments                           = static_cast<u32>( GetInteger( child, 8 ) );
			p.rings                              = static_cast<u32>( GetInteger( child, 9 ) );
		}
	}

	outAsset = std::move( asset );
	return true;
}
