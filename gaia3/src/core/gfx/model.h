#pragma once

#include <core/gfx/material.h>
#include <core/gfx/meshBuffers.h>
#include <core/gfx/poseBuffer.h>
#include <core/gfx/renderer/rendererTypes.h>
#include <core/math/boundingBox.h>
#include <core/model/matrixPalette.h>
#include <core/model/modelDefinition.h>
#include <core/model/modelDrawData.h>
#include <core/model/skeletonAsset.h>
#include <core/system/resource.h>
#include <core/system/resourceRef.h>

#include <string>
#include <vector>

class DrawableWriter;
class Shader;
struct Drawable;

// A model ready to draw: its definition, its buffers and its materials
class Model : public Resource
{
	RTTI_DECLARE_RESOURCE( Model )
public:
	Model();
	explicit Model( std::string_view path, ResourceState state = ResourceState::NotLoaded );
	~Model();

	bool LoadInternal() override;
	bool UnloadInternal() override;

	// Note: Computes the tangents when drawData has none. The materials are set when the model is linked, by loading it or with
	// ResourceManager::LinkResource
	void Build( ModelDefinition definition, ModelDrawData drawData );

	// Note: Counts the libraries of its mtllib lines, and the default one when some faces have no material
	bool UsesMaterialLibrary( const Material& library ) const;

	// Note: Sub-meshes without a material name use the first of the library. Names that aren't in it use the error material
	std::vector<const MaterialEntry*> FindMaterials( const Material& library ) const;

	// Note: In the model's space, without any pose
	const BoundingBox& GetBounds() const { return m_Definition.bounds; }
	const TriangleBvh& GetTriangles() const { return m_Definition.triangles; }

	// Note: All of them are empty for a model that nothing moves
	const SkeletonData&      GetSkeletonData() const { return m_Definition.skeletonData; }
	const DofData&           GetDofData() const { return m_Definition.dofData; }
	const MatrixPaletteData& GetPaletteData() const { return m_Definition.palette; }
	const std::string&       GetSkeletonName() const { return m_Definition.skeletonName; }

	// Note: A pose that doesn't fit the model, like an empty one, gives the bounds without a pose
	BoundingBox GetPosedBounds( const MatrixPalette& pose ) const { return m_Definition.GetPosedBounds( pose ); }

	// Note: For drawing it without a skeleton. It is empty when the bones at rest don't move anything, which isn't so for a skin that was saved
	// in another pose
	const MatrixPalette& GetRestPalette() const { return m_RestPalette; }
	const PoseBuffer&    GetRestPoseBuffer() const { return m_RestPoseBuffer; }

	// Note: The material of each sub-mesh, in order, for overrides that only change some. A null material isn't drawn
	std::vector<const MaterialEntry*> GetMaterials() const;

	// Note: Adds one drawable for each sub-mesh with a material, whose element is its index. overrideMaterials replaces all of them when it has
	// one per sub-mesh. The boxes follow the pose and the writer's model matrix
	void GatherDrawables( DrawableWriter& writer, const std::vector<const MaterialEntry*>& overrideMaterials, const MatrixPalette* palette = nullptr ) const;

	// Note: Draws the sub-mesh of the drawable. The renderer already bound its shader and material. A pose buffer that doesn't fit the model is
	// ignored
	void Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass, const PoseBuffer* poseBuffer = nullptr ) const;

	// Note: The renderer sets the object's id
	void Editor_DrawPick( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const Shader& pickShader, const PoseBuffer* poseBuffer = nullptr ) const;

protected:
	void GetReferences( std::vector<ResourceRefBase*>& outReferences ) override;
	bool LinkInternal() override;

	// Note: These don't need a GPU, so a derived model can fill them by hand
	ModelDefinition            m_Definition;
	ResourceRef<SkeletonAsset> m_Skeleton;

private:
	// Note: An empty name uses the default library. Other names look in the model's own materials first
	const MaterialEntry* FindSlotMaterial( const std::string& slot ) const;
	const MaterialEntry* FindErrorMaterial() const;

	// Note: Checks that the model still has the bones of its .skel, as the file can change after the model was exported
	void LinkSkeleton();

	void BuildRestPalette();

	// Note: Returns false when the pose doesn't fit the model
	bool BindPose( const PoseBuffer* poseBuffer ) const;

	struct SubMesh
	{
		u32                  indexOffset = 0;
		u32                  indexCount  = 0;
		BoundingBox          bounds;
		std::string          materialSlot;
		const MaterialEntry* material = nullptr;
	};

	MeshBuffers   m_Buffers;
	MatrixPalette m_RestPalette;
	PoseBuffer    m_RestPoseBuffer;

	std::vector<SubMesh> m_SubMeshes;

	// Note: Has the default library too when some faces have no material
	std::vector<ResourceRef<Material>> m_Libraries;
	ResourceRef<Material>              m_DefaultLibrary{ Material::kDefaultName };
	ResourceRef<Material>              m_ErrorLibrary{ Material::kErrorName };

	// Note: The sub-meshes point into it, so it can't change once the model is linked
	std::vector<MaterialEntry> m_OwnMaterials;
};
