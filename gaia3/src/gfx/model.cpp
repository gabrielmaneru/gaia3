#include "model.h"

#include <core/app.h>
#include <core/log.h>
#include <gfx/material.h>
#include <gfx/model/matrixPalette.h>
#include <gfx/model/utils/fbxFile.h>
#include <gfx/model/utils/objFile.h>
#include <gfx/shader.h>

#include <glad/glad.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <filesystem>
#include <unordered_map>

RTTI_DEFINE_RESOURCE( Model,
                      RTTI_RESOURCE_FOLDER( "models" ),
                      RTTI_RESOURCE_EXTENSIONS( ".obj", ".fbx" ) )

namespace
{
template <typename T>
u32 CreateAttributeBuffer( u32 attribute, const std::vector<T>& data )
{
	static_assert( sizeof( T ) % sizeof( float ) == 0, "Attribute types must only contain floats" );

	u32 buffer = 0;
	glGenBuffers( 1, &buffer );
	glBindBuffer( GL_ARRAY_BUFFER, buffer );
	glBufferData( GL_ARRAY_BUFFER, data.size() * sizeof( T ), data.data(), GL_STATIC_DRAW );

	glVertexAttribPointer( attribute, sizeof( T ) / sizeof( float ), GL_FLOAT, GL_FALSE, sizeof( T ), nullptr );
	glEnableVertexAttribArray( attribute );

	return buffer;
}

// Note: Read as a uvec4 by the shaders
u32 CreateIndexAttributeBuffer( u32 attribute, const std::vector<std::array<u32, 4>>& data )
{
	u32 buffer = 0;
	glGenBuffers( 1, &buffer );
	glBindBuffer( GL_ARRAY_BUFFER, buffer );
	glBufferData( GL_ARRAY_BUFFER, data.size() * sizeof( std::array<u32, 4> ), data.data(), GL_STATIC_DRAW );

	glVertexAttribIPointer( attribute, 4, GL_UNSIGNED_INT, sizeof( std::array<u32, 4> ), nullptr );
	glEnableVertexAttribArray( attribute );

	return buffer;
}

bool ImportModel( std::string_view path, ModelData& outData )
{
	std::string extension = std::filesystem::path( path ).extension().string();
	std::transform( extension.begin(), extension.end(), extension.begin(), []( unsigned char c ) { return static_cast<char>( std::tolower( c ) ); } );
	if( extension == ".obj" )
		return ObjFile::Import( path, outData );
	if( extension == ".fbx" )
		return FbxFile::Import( path, outData );

	GAIA_ERROR( "Model: no importer for {}", path );
	return false;
}

// Note: No material uses the default library, a named one the model's own materials first
const MaterialEntry* FindSlotMaterial( const std::vector<MaterialEntry>& ownMaterials, const std::vector<shared<Material>>& libraries, const Material* defaultLibrary, const std::string& slot, std::string_view requester )
{
	if( slot.empty() )
	{
		const MaterialEntry* defaultMaterial = defaultLibrary != nullptr ? defaultLibrary->FindEntry( "" ) : nullptr;
		if( defaultMaterial == nullptr )
		{
			GAIA_ERROR( "{}: the {} material is not available, so faces without a material won't draw", requester, Material::kDefaultName );
		}
		return defaultMaterial;
	}

	for( const MaterialEntry& material : ownMaterials )
	{
		if( material.data.name == slot )
			return &material;
	}

	for( const shared<Material>& library : libraries )
	{
		if( const MaterialEntry* material = library->FindEntry( slot ) )
			return material;
	}

	GAIA_WARN( "{}: material {} is not in its material libraries, using {}", requester, slot, Material::kErrorName );
	return Material::FindErrorEntry( requester );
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
	ModelData data;
	if( !ImportModel( GetPath(), data ) )
	{
		return false;
	}

	return Build( std::move( data ) );
}

bool Model::Build( ModelData data )
{
	if( m_VertexArray != 0 )
	{
		UnloadInternal();
	}

	m_Bounds = data.GetBoundingVolume();

	// Note: OBJ files have no tangents
	if( data.tangents.size() != data.positions.size() )
	{
		data.ComputeTangents();
	}

	// Note: Must match the attribute locations in the shaders
	constexpr u32 kPositionAttribute   = 0;
	constexpr u32 kNormalAttribute     = 1;
	constexpr u32 kUVAttribute         = 2;
	constexpr u32 kTangentAttribute    = 3;
	constexpr u32 kBoneIndexAttribute  = 4;
	constexpr u32 kBoneWeightAttribute = 5;

	glGenVertexArrays( 1, &m_VertexArray );
	glBindVertexArray( m_VertexArray );
	{
		m_PositionBuffer = CreateAttributeBuffer( kPositionAttribute, data.positions );
		m_NormalBuffer   = CreateAttributeBuffer( kNormalAttribute, data.normals );
		m_UVBuffer       = CreateAttributeBuffer( kUVAttribute, data.uvs );
		m_TangentBuffer  = CreateAttributeBuffer( kTangentAttribute, data.tangents );

		if( !data.skeletonData.IsEmpty() && data.boneIndices.size() == data.positions.size() && data.boneWeights.size() == data.positions.size() )
		{
			m_BoneIndexBuffer  = CreateIndexAttributeBuffer( kBoneIndexAttribute, data.boneIndices );
			m_BoneWeightBuffer = CreateAttributeBuffer( kBoneWeightAttribute, data.boneWeights );
			glGenBuffers( 1, &m_PoseBuffer );
			m_SkeletonData = std::move( data.skeletonData );
			m_Palette      = std::move( data.palette );
			m_AnimationLib = std::move( data.animationLib );
		}

		glGenBuffers( 1, &m_IndexBuffer );
		glBindBuffer( GL_ELEMENT_ARRAY_BUFFER, m_IndexBuffer );
		glBufferData( GL_ELEMENT_ARRAY_BUFFER, data.indices.size() * sizeof( u32 ), data.indices.data(), GL_STATIC_DRAW );
	}
	glBindVertexArray( 0 );
	glBindBuffer( GL_ARRAY_BUFFER, 0 );
	glBindBuffer( GL_ELEMENT_ARRAY_BUFFER, 0 );

	const std::string requester = "Model " + std::string( GetName() );
	ResourceManager&  manager   = App::GetSession().GetResourceManager();

	// Note: Libraries are found by file name, wherever the .mtl file is
	for( const std::string& libraryFile : data.materialLibraries )
	{
		const std::string libraryName = std::filesystem::path( libraryFile ).stem().string();
		if( shared<Material> library = manager.FindResource<Material>( libraryName, true ) )
		{
			m_Libraries.push_back( library );
		}
		else
		{
			GAIA_WARN( "{}: material library {} is not available", requester, libraryFile );
		}
	}

	// Note: All made before the sub-meshes point into the list, so it never moves
	for( MaterialData& materialData : data.materials )
	{
		MaterialEntry entry;
		if( Material::MakeEntry( std::move( materialData ), requester, entry ) )
		{
			m_OwnMaterials.push_back( std::move( entry ) );
		}
	}

	shared<Material> defaultLibrary = manager.FindResource<Material>( Material::kDefaultName, true );

	// Note: Many meshes share a material, so each slot is looked up once
	std::unordered_map<std::string, const MaterialEntry*> slotMaterials;
	for( const MeshData& mesh : data.meshes )
	{
		for( const SubMeshData& subMeshData : mesh.subMeshes )
		{
			const auto [slotIt, bNewSlot] = slotMaterials.try_emplace( subMeshData.materialSlot );
			if( bNewSlot )
			{
				slotIt->second = FindSlotMaterial( m_OwnMaterials, m_Libraries, defaultLibrary.get(), subMeshData.materialSlot, requester );
			}

			SubMesh subMesh;
			subMesh.indexOffset  = subMeshData.indexOffset;
			subMesh.indexCount   = subMeshData.indexCount;
			subMesh.materialSlot = subMeshData.materialSlot;
			subMesh.material     = slotIt->second;
			m_SubMeshes.push_back( subMesh );
		}
	}

	// Note: The default library only counts as the model's own when some faces have no material
	if( defaultLibrary != nullptr && slotMaterials.contains( "" ) )
	{
		m_Libraries.push_back( defaultLibrary );
	}

	GAIA_INFO( "Model {}: {} vertices, {} triangles, {} meshes, {} sub-meshes", GetName(), data.positions.size(), data.indices.size() / 3, data.meshes.size(), m_SubMeshes.size() );

	// Note: Kept for raycasts, the last use of data
	m_Triangles.SetMesh( std::move( data.positions ), std::move( data.indices ) );

	return true;
}

bool Model::UnloadInternal()
{
	const u32 buffers[] = { m_PositionBuffer, m_NormalBuffer, m_UVBuffer, m_TangentBuffer, m_IndexBuffer, m_BoneIndexBuffer, m_BoneWeightBuffer, m_PoseBuffer };
	glDeleteBuffers( 8, buffers );
	glDeleteVertexArrays( 1, &m_VertexArray );

	m_VertexArray    = 0;
	m_PositionBuffer = 0;
	m_NormalBuffer   = 0;
	m_UVBuffer       = 0;
	m_TangentBuffer  = 0;
	m_IndexBuffer    = 0;

	m_BoneIndexBuffer  = 0;
	m_BoneWeightBuffer = 0;
	m_PoseBuffer       = 0;
	m_Bounds           = BoundingBox();
	m_Triangles.Clear();
	m_SkeletonData = SkeletonData();
	m_Palette      = MatrixPaletteData();
	m_AnimationLib = AnimationLibrary();

	m_SubMeshes.clear();
	m_Libraries.clear();
	m_OwnMaterials.clear();

	return true;
}

bool Model::UsesMaterialLibrary( std::string_view libraryName ) const
{
	// Note: "models/sponza" and "sponza" are the same library when they are the same file
	const shared<Material> library = App::GetSession().GetResourceManager().FindResource<Material>( libraryName );
	return library != nullptr && std::find( m_Libraries.begin(), m_Libraries.end(), library ) != m_Libraries.end();
}

std::vector<const MaterialEntry*> Model::FindMaterials( const Material& library ) const
{
	const std::string requester = "Model " + std::string( GetName() );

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
				GAIA_WARN( "{}: material {} is not in {}, using {}", requester, subMesh.materialSlot, library.GetName(), Material::kErrorName );
				slotIt->second = Material::FindErrorEntry( requester );
			}
		}

		materials.push_back( slotIt->second );
	}

	return materials;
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

BoundingBox Model::GetPosedBounds( const SkeletonPose* pose ) const
{
	if( pose == nullptr || pose->IsEmpty() || pose->matrices.size() != m_Palette.entries.size() )
		return m_Bounds;

	return pose->GetPosedBounds( m_Bounds );
}

bool Model::RaycastWorld( const Ray& ray, const Matrix44& modelMatrix, float maxDistance, RayHit& outHit, u32& outTriangle ) const
{
	return m_Triangles.RaycastWorld( ray, modelMatrix, maxDistance, outHit, outTriangle );
}

bool Model::BindPose( const SkeletonPose* pose ) const
{
	if( pose == nullptr || m_PoseBuffer == 0 || pose->IsEmpty() || pose->matrices.size() != m_Palette.entries.size() )
		return false;

	// Note: Must match the pose buffer binding in the shaders
	constexpr u32 kPoseBinding = 0;
	static_assert( sizeof( Matrix44 ) == 16 * sizeof( float ), "The pose buffer holds plain 4x4 float matrices" );

	// Note: A new buffer each draw, the model can be drawn in several poses
	glBindBuffer( GL_SHADER_STORAGE_BUFFER, m_PoseBuffer );
	glBufferData( GL_SHADER_STORAGE_BUFFER, pose->matrices.size() * sizeof( Matrix44 ), pose->matrices.data(), GL_STREAM_DRAW );
	glBindBufferBase( GL_SHADER_STORAGE_BUFFER, kPoseBinding, m_PoseBuffer );
	glBindBuffer( GL_SHADER_STORAGE_BUFFER, 0 );
	return true;
}

void Model::Draw( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const SkeletonPose* pose ) const
{
	const bool bOverride = overrideMaterials.size() == m_SubMeshes.size();
	const bool bPosed    = BindPose( pose );

	glBindVertexArray( m_VertexArray );

	for( u64 i = 0; i < m_SubMeshes.size(); ++i )
	{
		const SubMesh&       subMesh  = m_SubMeshes[i];
		const MaterialEntry* material = bOverride ? overrideMaterials[i] : subMesh.material;
		if( material == nullptr )
			continue;

		material->Bind( context );
		if( material->shader != nullptr )
		{
			material->shader->SetInt( "u_Posed", bPosed ? 1 : 0 );
		}

		const u64 byteOffset = static_cast<u64>( subMesh.indexOffset ) * sizeof( u32 );
		glDrawElements( GL_TRIANGLES, subMesh.indexCount, GL_UNSIGNED_INT, reinterpret_cast<const void*>( byteOffset ) );
	}

	glBindVertexArray( 0 );
}

void Model::DrawShadow( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const Shader& shadowShader, const SkeletonPose* pose ) const
{
	DrawSurface( context, overrideMaterials, shadowShader, context.shadowMatrix, false, pose );
}

void Model::DrawPick( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const Shader& pickShader, const SkeletonPose* pose ) const
{
	DrawSurface( context, overrideMaterials, pickShader, context.projection * context.view, true, pose );
}

void Model::DrawSurface( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const Shader& shader, const Matrix44& viewProjection, bool bFirstTriangle, const SkeletonPose* pose ) const
{
	const bool bOverride = overrideMaterials.size() == m_SubMeshes.size();
	const bool bPosed    = BindPose( pose );

	glBindVertexArray( m_VertexArray );

	for( u64 i = 0; i < m_SubMeshes.size(); ++i )
	{
		const SubMesh&       subMesh  = m_SubMeshes[i];
		const MaterialEntry* material = bOverride ? overrideMaterials[i] : subMesh.material;
		if( material == nullptr )
			continue;

		material->BindSurface( context, viewProjection, shader );
		shader.SetInt( "u_Posed", bPosed ? 1 : 0 );
		if( bFirstTriangle )
		{
			shader.SetUInt( "u_FirstTriangle", subMesh.indexOffset / 3 );
		}

		const u64 byteOffset = static_cast<u64>( subMesh.indexOffset ) * sizeof( u32 );
		glDrawElements( GL_TRIANGLES, subMesh.indexCount, GL_UNSIGNED_INT, reinterpret_cast<const void*>( byteOffset ) );
	}

	glBindVertexArray( 0 );
}
