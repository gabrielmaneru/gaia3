#pragma once

#include <gfx/model/modelData.h>
#include <gfx/renderer/rendererTypes.h>
#include <math/spatial/triangleBvh.h>
#include <system/resource.h>

#include <string>
#include <vector>

class Material;
class Shader;
struct MaterialEntry;
struct SkeletonPose;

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
	const MatrixPaletteData& GetMatrixPalette() const { return m_Palette; }
	const AnimationLibrary&  GetAnimationLib() const { return m_AnimationLib; }

	// Note: In model space, as built
	const BoundingBox& GetBounds() const { return m_Bounds; }

	// Note: A pose that doesn't fit the palette gives the bounds as built, as the draws use the model as built then
	BoundingBox GetPosedBounds( const SkeletonPose* pose ) const;

	// Note: The nearest triangle, placed by modelMatrix, in world space like the ray. A skinned model is tested as built,
	// not in its pose
	bool RaycastWorld( const Ray& ray, const Matrix44& modelMatrix, float maxDistance, RayHit& outHit, u32& outTriangle ) const;

	// Note: Each sub-mesh's own, in order, for overrides that change only some. A null one isn't drawn
	std::vector<const MaterialEntry*> GetMaterials() const;

	// Note: pose of another size than the palette draws it as built
	void Draw( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const SkeletonPose* pose = nullptr ) const;

	void DrawShadow( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const Shader& shadowShader, const SkeletonPose* pose = nullptr ) const;

	// Note: The renderer sets which object it is
	void DrawPick( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const Shader& pickShader, const SkeletonPose* pose = nullptr ) const;

private:
	// Note: bFirstTriangle tells the shader where each sub-mesh starts, for the pick pass
	void DrawSurface( const DrawContext& context, const std::vector<const MaterialEntry*>& overrideMaterials, const Shader& shader, const Matrix44& viewProjection, bool bFirstTriangle, const SkeletonPose* pose ) const;

	// Note: False when the pose doesn't fit the model
	bool BindPose( const SkeletonPose* pose ) const;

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

	// Note: Only made for a model something moves
	u32 m_BoneIndexBuffer  = 0;
	u32 m_BoneWeightBuffer = 0;
	u32 m_PoseBuffer       = 0;

	BoundingBox       m_Bounds;
	TriangleBvh       m_Triangles;
	SkeletonData      m_SkeletonData;
	MatrixPaletteData m_Palette;
	AnimationLibrary  m_AnimationLib;

	std::vector<SubMesh> m_SubMeshes;

	// Note: Also keeps the libraries loaded
	std::vector<shared<Material>> m_Libraries;

	// Note: The sub-meshes point into it, so it isn't changed once built
	std::vector<MaterialEntry> m_OwnMaterials;
};
