#pragma once

#include <gfx/model/modelData.h>
#include <gfx/model/poseBuffer.h>
#include <gfx/renderer/rendererTypes.h>
#include <math/spatial/triangleBvh.h>
#include <system/resource.h>

#include <string>
#include <vector>

class DrawableWriter;
class Material;
class Shader;
struct Drawable;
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

	// Note: Tangents are worked out when data has none
	bool Build( ModelData data );

	// Note: Its mtllib libraries, and default when some faces have no material
	bool UsesMaterialLibrary( std::string_view libraryName ) const;

	// Note: Sub-meshes without a name use the library's first material, missing names the error one
	std::vector<const MaterialEntry*> FindMaterials( const Material& library ) const;

	// Note: All empty for a model nothing moves
	const SkeletonData&      GetSkeletonData() const { return m_SkeletonData; }
	const MatrixPaletteData& GetMatrixPaletteData() const { return m_PaletteData; }
	const AnimationLibrary&  GetAnimationLib() const { return m_AnimationLib; }

	// Note: For whoever draws it without a skeleton. Empty when its bones at rest leave it as built, which a skin saved in another
	// pose doesn't
	const MatrixPalette& GetRestPalette() const { return m_RestPalette; }
	const PoseBuffer&    GetRestPoseBuffer() const { return m_RestPoseBuffer; }

	// Note: In model space, as built
	const BoundingBox& GetBounds() const { return m_Bounds; }
	const TriangleBvh& GetTriangles() const { return m_Triangles; }

	// Note: A palette that doesn't fit the model gives the bounds as built, as the draws use the model as built then
	BoundingBox GetPosedBounds( const MatrixPalette* palette ) const;

	// Note: The nearest triangle, placed by modelMatrix, in world space like the ray. A skinned model is tested as built,
	// not in its pose
	bool RaycastWorld( const Ray& ray, const Matrix44& modelMatrix, float maxDistance, RayHit& outHit, u32& outTriangle ) const;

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

private:
	struct SubMesh;

	void BuildRestPalette();

	bool Fits( const MatrixPalette* palette ) const;

	// Note: False when the pose doesn't fit the model
	bool BindPose( const PoseBuffer* poseBuffer ) const;

	void DrawElements( const SubMesh& subMesh ) const;

	struct SubMesh
	{
		u32                  indexOffset = 0;
		u32                  indexCount  = 0;
		BoundingBox          bounds;
		std::string          materialSlot;
		const MaterialEntry* material = nullptr;
	};

	u32 m_VertexArray    = 0;
	u32 m_PositionBuffer = 0;
	u32 m_NormalBuffer   = 0;
	u32 m_UVBuffer       = 0;
	u32 m_TangentBuffer  = 0;
	u32 m_IndexBuffer    = 0;

	// Note: Only made for a model something moves
	u32 m_BoneIndexBuffer  = 0;
	u32 m_BoneWeightBuffer = 0;

	BoundingBox       m_Bounds;
	TriangleBvh       m_Triangles;
	SkeletonData      m_SkeletonData;
	MatrixPaletteData m_PaletteData;
	AnimationLibrary  m_AnimationLib;
	MatrixPalette     m_RestPalette;
	PoseBuffer        m_RestPoseBuffer;

	std::vector<SubMesh> m_SubMeshes;

	// Note: Also keeps the libraries loaded
	std::vector<shared<Material>> m_Libraries;

	// Note: The sub-meshes point into it, so it isn't changed once built
	std::vector<MaterialEntry> m_OwnMaterials;
};
