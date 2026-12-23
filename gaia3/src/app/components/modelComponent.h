#pragma once

#include <app/scene/componentFactory.h>
#include <core/gfx/material.h>
#include <core/gfx/poseBuffer.h>
#include <core/gfx/renderer/rendererTypes.h>
#include <core/model/matrixPalette.h>
#include <core/system/resourceRef.h>

#include <string_view>
#include <vector>

class Model;

// Sent by an entity when the model of its ModelComponent changes, or it no longer has one
struct ModelChanged
{
};

// Draws a model. The only one of its entity that holds it, the others ask for it with GetModel each time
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
	// Note: As built, not in its pose
	bool RaycastWorld( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle ) const override;

	// Note: A hidden one keeps its model and pose, but nothing draws it, picks it or hits it
	bool IsVisible() const { return m_bVisible; }
	void SetVisible( bool bVisible ) { m_bVisible = bVisible; }

	void SetModel( std::string_view modelName );

	// Note: An empty name goes back to the model's own material libraries
	bool               SetMaterialOverride( std::string_view libraryName );
	const std::string& GetMaterialOverride() const { return m_MaterialOverride.GetName(); }

	// Note: Null until a model is set and loaded. Tests have their own
	virtual const Model* GetModel() const;

	// Note: Of the entity's skeleton, worked out once a frame for the draws. At rest without one
	const MatrixPalette& GetPalette() const;

private:
	void PrepareDraw() override;
	void GatherDrawables( DrawableWriter& writer ) const override;
	void Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass ) const override;
	void Editor_DrawPick( const DrawContext& context, const Shader& pickShader ) const override;
	void ResolveModel();
	void ResolveMaterialOverride();
	bool IsModelLibrary( std::string_view libraryName ) const;

	const PoseBuffer& GetPoseBuffer() const;

	ResourceRef<Model> m_Model;

	// Note: Empty uses the model's own libraries
	ResourceRef<Material> m_MaterialOverride{ "", Material::kErrorName };

	// Note: Looked up once when the override or the model changes, so drawing doesn't search by name
	std::vector<const MaterialEntry*> m_SubMeshOverrides;

	bool m_bVisible = true;

	MatrixPalette m_Palette;
	PoseBuffer    m_PoseBuffer;
};
