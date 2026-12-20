#pragma once

#include <gfx/model/matrixPalette.h>
#include <gfx/model/poseBuffer.h>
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

	void Editor_OnPropertyChanged( std::string_view propertyName ) override;
	void Editor_DrawInspector() override;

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

	// Note: The bones of its model, null without any. Tests have their own
	virtual const SkeletonData* GetSkeletonData() const;

	// Note: Of the entity's skeleton, worked out once a frame for the draws. At rest without one
	const MatrixPalette& GetPalette() const;

private:
	void PrepareDraw() override;
	void GatherDrawables( DrawableWriter& writer ) const override;
	void Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass ) const override;
	void Editor_DrawPick( const DrawContext& context, const Shader& pickShader ) const override;
	void ResolveResources();

	const PoseBuffer& GetPoseBuffer() const;

	ResourceRef<Model> m_Model;

	// Note: Empty uses the model's own libraries
	ResourceRef<Material> m_MaterialOverride;

	// Note: Looked up once when the override or the model changes, so drawing doesn't search by name
	std::vector<const MaterialEntry*> m_SubMeshOverrides;

	bool m_bVisible = true;

	// Note: The one whose bones the entity's skeleton has, so they are there until it changes to others
	shared<Model> m_SkeletonModel;

	MatrixPalette m_Palette;
	PoseBuffer    m_PoseBuffer;
};
