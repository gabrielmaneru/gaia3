#pragma once

#include <gfx/model/matrixPalette.h>
#include <gfx/model/poseBuffer.h>
#include <gfx/model/skeleton.h>
#include <gfx/renderer/rendererTypes.h>
#include <scene/componentFactory.h>
#include <system/resourceRef.h>

#include <string_view>
#include <vector>

class Material;
class Model;
struct MaterialEntry;

class ModelComponent : public Component, public Renderable
{
	RTTI_DECLARE_COMP( ModelComponent, Component )
public:
	ModelComponent() = default;

	void OnAddComponent() override;
	void OnRemoveComponent() override;
	void OnPropertyChanged( std::string_view propertyName ) override;

	void DrawInspector() override;

	Matrix44    GetModelMatrix() const override;
	BoundingBox GetWorldBoundingBox() const override;
	bool        RaycastWorld( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle ) const override;

	// Note: A hidden one keeps its model and pose, but nothing draws it, picks it or hits it
	bool IsVisible() const { return m_bVisible; }
	void SetVisible( bool bVisible ) { m_bVisible = bVisible; }

	void SetModel( std::string_view modelName );

	// Note: An empty name goes back to the model's own material libraries
	bool               SetMaterialOverride( std::string_view libraryName );
	const std::string& GetMaterialOverride() const { return m_MaterialOverride.GetName(); }

	// Note: Null until a model is set and loaded
	const Model* GetModel() const;

	// Note: Empty for a model nothing moves, at rest until something like an AnimationComponent poses it
	Skeleton&       GetSkeleton() { return m_Skeleton; }
	const Skeleton& GetSkeleton() const { return m_Skeleton; }

	// Note: Back to rest, once nothing poses it
	void ResetSkeleton();

	// Note: Built from the skeleton once a frame for the draws
	const SkeletonPose& GetPose() const { return m_Pose; }

private:
	void PrepareDraw() override;
	void GatherDrawables( DrawableWriter& writer ) const override;
	void Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass ) const override;
	void DrawPick( const DrawContext& context, const Shader& pickShader ) const override;
	void ResolveResources();

	ResourceRef<Model> m_Model;

	// Note: Empty uses the model's own libraries
	ResourceRef<Material> m_MaterialOverride;

	// Note: Looked up once when the override or the model changes, so drawing doesn't search by name
	std::vector<const MaterialEntry*> m_SubMeshOverrides;

	bool m_bVisible = true;

	Skeleton     m_Skeleton;
	SkeletonPose m_Pose;
	PoseBuffer   m_PoseBuffer;
};
