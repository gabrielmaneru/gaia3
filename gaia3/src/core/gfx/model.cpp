#include "model.h"

#include <core/gfx/material.h>
#include <core/gfx/poseBuffer.h>
#include <core/gfx/renderer/drawList.h>
#include <core/gfx/shader.h>
#include <core/model/formats/fbxFile.h>
#include <core/model/formats/objFile.h>
#include <core/system/log.h>
#include <core/utils/text.h>

#include <filesystem>
#include <unordered_map>

RTTI_DEFINE_RESOURCE( Model,
                      RTTI_RESOURCE_FOLDER( "models" ),
                      RTTI_RESOURCE_EXTENSIONS( ".obj", ".fbx" ) )

namespace
{
bool ImportModel( std::string_view path, ModelDefinition& outDefinition, ModelDrawData& outDrawData )
{
	const std::string extension = ToLower( std::filesystem::path( path ).extension().string() );
	if( extension == ".obj" )
		return ObjFile::Import( path, outDefinition, outDrawData );
	if( extension == ".fbx" )
		return FbxFile::Import( path, outDefinition, outDrawData );

	GAIA_ERROR( "Model: no importer for {}", path );
	return false;
}

} // namespace

Model::Model()
    : Resource( "", ResourceState::New )
{
}

Model::Model( std::string_view path, ResourceState state )
    : Resource( path, state )
{
}

Model::~Model()
{
}

bool Model::LoadInternal()
{
	ModelDefinition definition;
	ModelDrawData   drawData;
	if( !ImportModel( GetPath(), definition, drawData ) )
	{
		return false;
	}

	Build( std::move( definition ), std::move( drawData ) );
	return true;
}

void Model::Build( ModelDefinition definition, ModelDrawData drawData )
{
	UnloadInternal();

	// Note: OBJ files have no tangents
	if( drawData.tangents.size() != drawData.positions.size() )
	{
		drawData.ComputeTangents();
	}

	m_Definition = std::move( definition );
	m_Skeleton.SetName( m_Definition.skeletonName );
	m_Buffers.Create( drawData );
	BuildRestPalette();

	// Note: Libraries are found by file name, in any folder
	for( const std::string& libraryFile : drawData.materialLibraries )
	{
		m_Libraries.emplace_back( std::filesystem::path( libraryFile ).filename().string() );
	}

	for( MaterialData& materialData : drawData.materials )
	{
		m_OwnMaterials.emplace_back( std::move( materialData ) );
	}

	for( const MeshData& mesh : drawData.meshes )
	{
		for( const SubMeshData& subMeshData : mesh.subMeshes )
		{
			SubMesh subMesh;
			subMesh.indexOffset  = subMeshData.indexOffset;
			subMesh.indexCount   = subMeshData.indexCount;
			subMesh.materialSlot = subMeshData.materialSlot;
			for( u32 i = subMesh.indexOffset; i < subMesh.indexOffset + subMesh.indexCount && i < drawData.indices.size(); ++i )
			{
				subMesh.bounds.Add( drawData.positions[drawData.indices[i]] );
			}
			m_SubMeshes.push_back( subMesh );
		}
	}

	GAIA_INFO( "Model {}: {} vertices, {} triangles, {} meshes, {} sub-meshes", GetName(), drawData.positions.size(), drawData.indices.size() / 3, drawData.meshes.size(), m_SubMeshes.size() );
}

void Model::GetReferences( std::vector<ResourceRefBase*>& outReferences )
{
	for( ResourceRef<Material>& library : m_Libraries )
	{
		outReferences.push_back( &library );
	}
	outReferences.push_back( &m_Skeleton );
	outReferences.push_back( &m_DefaultLibrary );
	outReferences.push_back( &m_ErrorLibrary );

	for( MaterialEntry& material : m_OwnMaterials )
	{
		material.GetReferences( outReferences );
	}
}

bool Model::LinkInternal()
{
	LinkSkeleton();

	// Note: Missing references don't make the model fail, as the rest can still be drawn
	const std::string requester = "Model " + std::string( GetName() );
	std::erase_if( m_Libraries, [&requester]( const ResourceRef<Material>& library ) {
		if( library.GetPointer() == nullptr )
		{
			GAIA_WARN( "{}: material library {} is not available", requester, library.GetName() );
		}
		return library.GetPointer() == nullptr;
	} );

	// Note: Done before the sub-meshes point into the list, so it never changes afterwards
	std::erase_if( m_OwnMaterials, [&requester]( const MaterialEntry& material ) { return !material.CheckReferences( requester ); } );

	// Note: Many sub-meshes share a material, so each slot is looked up once
	std::unordered_map<std::string, const MaterialEntry*> slotMaterials;
	for( SubMesh& subMesh : m_SubMeshes )
	{
		const auto [slotIt, bNewSlot] = slotMaterials.try_emplace( subMesh.materialSlot );
		if( bNewSlot )
		{
			slotIt->second = FindSlotMaterial( subMesh.materialSlot );
		}
		subMesh.material = slotIt->second;
	}

	// Note: The default library only belongs to the model when some faces have no material
	if( m_DefaultLibrary.GetPointer() != nullptr && slotMaterials.contains( "" ) )
	{
		m_Libraries.push_back( m_DefaultLibrary );
	}
	return true;
}

const MaterialEntry* Model::FindSlotMaterial( const std::string& slot ) const
{
	if( slot.empty() )
	{
		const Material*      defaultLibrary  = m_DefaultLibrary.GetPointer();
		const MaterialEntry* defaultMaterial = defaultLibrary != nullptr ? defaultLibrary->FindEntry( "" ) : nullptr;
		if( defaultMaterial == nullptr )
		{
			GAIA_ERROR( "Model {}: the {} material is not available, so faces without a material won't draw", GetName(), Material::kDefaultName );
		}
		return defaultMaterial;
	}

	for( const MaterialEntry& material : m_OwnMaterials )
	{
		if( material.data.name == slot )
			return &material;
	}

	for( const ResourceRef<Material>& library : m_Libraries )
	{
		if( const MaterialEntry* material = library.GetPointer()->FindEntry( slot ) )
			return material;
	}

	GAIA_WARN( "Model {}: material {} is not in its material libraries, using {}", GetName(), slot, Material::kErrorName );
	return FindErrorMaterial();
}

const MaterialEntry* Model::FindErrorMaterial() const
{
	const Material*      errorLibrary  = m_ErrorLibrary.GetPointer();
	const MaterialEntry* errorMaterial = errorLibrary != nullptr ? errorLibrary->FindEntry( "" ) : nullptr;
	if( errorMaterial == nullptr )
	{
		GAIA_ERROR( "Model {}: the {} material is not available, so nothing draws in its place", GetName(), Material::kErrorName );
	}
	return errorMaterial;
}

void Model::LinkSkeleton()
{
	const std::string& name = m_Definition.skeletonName;
	if( name.empty() )
		return;

	if( m_Skeleton.GetPointer() == nullptr )
	{
		GAIA_ERROR( "Model {}: its skeleton {} is not available, so no clips move it", GetName(), name );
		return;
	}
	const std::string difference = m_Definition.LinkSkeleton( m_Skeleton.GetPointer()->GetHierarchy() );
	if( !difference.empty() )
	{
		GAIA_ERROR( "Model {}: it isn't up to date with {}.skel, {}, so no clips move it. Open it in the Model Editor and export it again", GetName(), name, difference );
	}
}

void Model::BuildRestPalette()
{
	constexpr float kTolerance = 1e-4f;

	Skeleton skeleton;
	skeleton.SetData( m_Definition.skeletonData );
	m_Definition.palette.GetPalette( skeleton, m_RestPalette );
	if( m_RestPalette.IsIdentity( kTolerance ) )
	{
		m_RestPalette.Clear();
	}
	m_RestPoseBuffer.Upload( m_RestPalette );
}

bool Model::UnloadInternal()
{
	m_Definition = ModelDefinition();
	m_Skeleton.SetName( "" );
	m_Buffers.Destroy();
	m_RestPalette.Clear();
	m_RestPoseBuffer.Destroy();

	m_SubMeshes.clear();
	m_Libraries.clear();
	m_OwnMaterials.clear();

	return true;
}

bool Model::UsesMaterialLibrary( const Material& library ) const
{
	for( const ResourceRef<Material>& used : m_Libraries )
	{
		if( used.GetPointer() == &library )
			return true;
	}
	return false;
}

std::vector<const MaterialEntry*> Model::FindMaterials( const Material& library ) const
{
	std::vector<const MaterialEntry*>                     materials;
	std::unordered_map<std::string, const MaterialEntry*> slotMaterials;
	for( const SubMesh& subMesh : m_SubMeshes )
	{
		const auto [slotIt, bNewSlot] = slotMaterials.try_emplace( subMesh.materialSlot );
		if( bNewSlot )
		{
			slotIt->second = library.FindEntry( subMesh.materialSlot );
			if( slotIt->second == nullptr )
			{
				GAIA_WARN( "Model {}: material {} is not in {}, using {}", GetName(), subMesh.materialSlot, library.GetName(), Material::kErrorName );
				slotIt->second = FindErrorMaterial();
			}
		}

		materials.push_back( slotIt->second );
	}

	return materials;
}

bool Model::BindPose( const PoseBuffer* poseBuffer ) const
{
	if( !m_Buffers.HasBones() || poseBuffer == nullptr || poseBuffer->IsEmpty() || poseBuffer->GetMatrixCount() != m_Definition.palette.entries.size() )
		return false;

	poseBuffer->Bind();
	return true;
}

std::vector<const MaterialEntry*> Model::GetMaterials() const
{
	std::vector<const MaterialEntry*> materials;
	for( const SubMesh& subMesh : m_SubMeshes )
	{
		materials.push_back( subMesh.material );
	}
	return materials;
}

void Model::GatherDrawables( DrawableWriter& writer, const std::vector<const MaterialEntry*>& overrideMaterials, const MatrixPalette* palette ) const
{
	const bool bOverride = overrideMaterials.size() == m_SubMeshes.size();
	const bool bPosed    = palette != nullptr && m_Definition.Fits( *palette );
	for( u32 i = 0; i < m_SubMeshes.size(); ++i )
	{
		const SubMesh&    subMesh = m_SubMeshes[i];
		const BoundingBox bounds  = bPosed ? palette->GetPosedBounds( subMesh.bounds ) : subMesh.bounds;
		writer.Add( i, bOverride ? overrideMaterials[i] : subMesh.material, bounds.Transformed( writer.GetModelMatrix() ) );
	}
}

void Model::Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass, const PoseBuffer* poseBuffer ) const
{
	if( drawable.element >= m_SubMeshes.size() || drawable.material == nullptr )
		return;

	const bool bPosed = BindPose( poseBuffer );

	// Note: The renderer already bound the shader and the material, so only the drawable's own values are left
	const Shader* shader = pass == DrawPass::Shadow ? context.shadowShader : drawable.material->shader.GetPointer();
	if( shader == nullptr )
		return;

	shader->SetMatrix44( "u_Model", context.model );
	shader->SetInt( "u_Posed", bPosed ? 1 : 0 );

	m_Buffers.Bind();
	m_Buffers.DrawRange( m_SubMeshes[drawable.element].indexOffset, m_SubMeshes[drawable.element].indexCount );
	m_Buffers.Unbind();
}

void Model::Editor_DrawPick( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const Shader& pickShader, const PoseBuffer* poseBuffer ) const
{
	const bool     bOverride      = overrideMaterials.size() == m_SubMeshes.size();
	const bool     bPosed         = BindPose( poseBuffer );
	const Matrix44 viewProjection = context.projection * context.view;

	m_Buffers.Bind();

	for( u64 i = 0; i < m_SubMeshes.size(); ++i )
	{
		const SubMesh&       subMesh  = m_SubMeshes[i];
		const MaterialEntry* material = bOverride ? overrideMaterials[i] : subMesh.material;
		if( material == nullptr )
			continue;

		material->BindSurface( context, viewProjection, pickShader );
		pickShader.SetInt( "u_Posed", bPosed ? 1 : 0 );

		// Note: The index where the sub-mesh starts, so the pick pass counts triangles over the whole model
		pickShader.SetUInt( "u_FirstTriangle", subMesh.indexOffset / 3 );
		m_Buffers.DrawRange( subMesh.indexOffset, subMesh.indexCount );
	}

	m_Buffers.Unbind();
}
