#pragma once

#include <core/gfx/material.h>
#include <core/gfx/meshBuffers.h>
#include <core/gfx/poseBuffer.h>
#include <core/gfx/renderer/rendererTypes.h>
#include <core/math/boundingBox.h>
#include <core/model/matrixPalette.h>
#include <core/model/modelDefinition.h>
#include <core/model/modelDrawData.h>
#include <core/system/resource.h>
#include <core/system/resourceRef.h>

#include <string>
#include <vector>

class DrawableWriter;
class Shader;
struct Drawable;

// A model as it is drawn: what it is, its buffers and its materials
class Model : public Resource
{
	RTTI_DECLARE_RESOURCE( Model )
public:
	Model();
	explicit Model( std::string_view path, ResourceState state = ResourceState::NotLoaded );
	~Model();

	bool LoadInternal() override;
	bool UnloadInternal() override;

	// Note: Tangents are worked out when drawData has none. Its materials are set when it is linked, by loading it or by
	// ResourceManager::LinkResource
	void Build( ModelDefinition definition, ModelDrawData drawData );

	// Note: Its mtllib libraries, and default when some faces have no material
	bool UsesMaterialLibrary( const Material& library ) const;

	// Note: Sub-meshes without a name use the library's first material, missing names the error one
	std::vector<const MaterialEntry*> FindMaterials( const Material& library ) const;

	// Note: In model space, as built
	const BoundingBox& GetBounds() const { return m_Definition.bounds; }
	const TriangleBvh& GetTriangles() const { return m_Definition.triangles; }

	// Note: All empty for a model nothing moves
	const SkeletonData&      GetSkeletonData() const { return m_Definition.skeletonData; }
	const MatrixPaletteData& GetPaletteData() const { return m_Definition.palette; }
	const AnimationLibrary&  GetAnimationLib() const { return m_Definition.animationLib; }

	// Note: As built with a pose that doesn't fit the model, like an empty one
	BoundingBox GetPosedBounds( const MatrixPalette& pose ) const { return m_Definition.GetPosedBounds( pose ); }

	// Note: For whoever draws it without a skeleton. Empty when its bones at rest leave it as built, which a skin saved in another
	// pose doesn't
	const MatrixPalette& GetRestPalette() const { return m_RestPalette; }
	const PoseBuffer&    GetRestPoseBuffer() const { return m_RestPoseBuffer; }

	// Note: Each sub-mesh's own, in order, for overrides that change only some. A null one isn't drawn
	std::vector<const MaterialEntry*> GetMaterials() const;

	// Note: One drawable per sub-mesh with a material, the element is its index. overrideMaterials replaces all of them
	// when it has one per sub-mesh. Each box is the sub-mesh's as posed, placed by the writer's model matrix
	void GatherDrawables( DrawableWriter& writer, const std::vector<const MaterialEntry*>& overrideMaterials, const MatrixPalette* palette = nullptr ) const;

	// Note: The drawable's sub-mesh, its shader and material already bound by the renderer. A pose buffer of another size
	// than the palette draws it as built
	void Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass, const PoseBuffer* poseBuffer = nullptr ) const;

	// Note: The renderer sets which object it is
	void Editor_DrawPick( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const Shader& pickShader, const PoseBuffer* poseBuffer = nullptr ) const;

protected:
	void GetReferences( std::vector<ResourceRefBase*>& outReferences ) override;
	bool LinkInternal() override;

	// Note: Tests fill it without the GPU
	ModelDefinition m_Definition;

private:
	// Note: No material uses the default library, a named one the model's own materials first
	const MaterialEntry* FindSlotMaterial( const std::string& slot ) const;
	const MaterialEntry* FindErrorMaterial() const;

	void BuildRestPalette();

	// Note: False when the pose doesn't fit the model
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

	// Note: The default one is added when some faces have no material
	std::vector<ResourceRef<Material>> m_Libraries;
	ResourceRef<Material>              m_DefaultLibrary{ Material::kDefaultName };
	ResourceRef<Material>              m_ErrorLibrary{ Material::kErrorName };

	// Note: The sub-meshes point into it, so it isn't changed once linked
	std::vector<MaterialEntry> m_OwnMaterials;
};
