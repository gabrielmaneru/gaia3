#pragma once

#include <gfx/model/modelData.h>
#include <gfx/rendererTypes.h>
#include <system/resource.h>

#include <string>
#include <vector>

class Material;
class Shader;
struct MaterialEntry;

class Model : public Resource
{
	RTTI_DECLARE_RESOURCE( Model )
public:
	Model();
	explicit Model( std::string_view path, ResourceState state = ResourceState::NotLoaded );
	~Model();

	bool LoadInternal() override;
	bool UnloadInternal() override;

	// Note: Uploads data to the GPU and finds its materials, replacing whatever the model had. LoadInternal builds from
	// the file, an editor builds from the copy it changed. Tangents are worked out when data has none
	bool Build( ModelData data );

	// Note: True for the libraries the model already draws with: its mtllib libraries, and default when some faces
	// have no material. Overriding with one of them would change nothing
	bool UsesMaterialLibrary( std::string_view libraryName ) const;

	// Note: The material of each sub-mesh, in order, found by its usemtl name in library instead of the model's own
	// libraries. Sub-meshes without a name use the library's first material, and missing names use the error one
	std::vector<const MaterialEntry*> FindMaterials( const Material& library ) const;

	// Note: What moves the model's vertices, its nodes, palette and clips. Empty for a model nothing moves
	const ModelSkeleton& GetSkeleton() const { return m_Skeleton; }

	// Note: Draws each sub-mesh with its own material, or with overrideMaterials when it holds one per sub-mesh. pose
	// is the palette of an animated model, see ModelSkeleton::BuildPalette, null or another size draws it as built
	void Draw( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const std::vector<Matrix44>* pose = nullptr ) const;

	// Note: Draws depth only into the shadow map, using each sub-mesh's material for culling and cut-outs
	void DrawShadow( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const Shader& shadowShader, const std::vector<Matrix44>* pose = nullptr ) const;

	// Note: Draws into the pick pass, seen through the camera, with each triangle's index in the whole model. The
	// renderer sets which object it is
	void DrawPick( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const Shader& pickShader, const std::vector<Matrix44>* pose = nullptr ) const;

private:
	// Note: What the shadow and pick passes share, the shape of every sub-mesh seen through viewProjection.
	// bFirstTriangle tells the shader where each sub-mesh starts, for the pick pass
	void DrawSurface( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const Shader& shader, const Matrix44& viewProjection, bool bFirstTriangle, const std::vector<Matrix44>* pose ) const;

	// Note: Uploads pose for the shaders to move the vertices with, true when it fits the model and they should
	bool BindPose( const std::vector<Matrix44>* pose ) const;

	struct SubMesh
	{
		u32                  indexOffset = 0;
		u32                  indexCount  = 0;
		std::string          materialSlot;
		const MaterialEntry* material = nullptr;
	};

	u32 m_VertexArray    = 0;
	u32 m_PositionBuffer = 0;
	u32 m_NormalBuffer   = 0;
	u32 m_UVBuffer       = 0;
	u32 m_TangentBuffer  = 0;
	u32 m_IndexBuffer    = 0;

	// Note: Only made for a model something moves, the bones of each vertex and the pose palette
	u32 m_BoneIndexBuffer  = 0;
	u32 m_BoneWeightBuffer = 0;
	u32 m_PoseBuffer       = 0;

	ModelSkeleton m_Skeleton;

	std::vector<SubMesh> m_SubMeshes;

	// Note: The libraries the sub-meshes' materials come from, which also keeps them loaded
	std::vector<shared<Material>> m_Libraries;

	// Note: The materials the model holds itself, like an FBX file's, the sub-meshes point into it, so it isn't changed
	// once built
	std::vector<MaterialEntry> m_OwnMaterials;
};
