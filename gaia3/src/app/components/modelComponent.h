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

// An entity sends it when the model of its ModelComponent changes, or when it is removed
struct ModelChanged
{
};

// Draws a model. It is the only component that holds the entity's model, and the others ask for it with GetModel each time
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
	// Note: Tests the model without its pose
	bool RaycastWorld( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle ) const override;

	// Note: A hidden component keeps its model and pose, but it isn't drawn, and clicks and rays ignore it
	bool IsVisible() const { return m_bVisible; }
	void SetVisible( bool bVisible ) { m_bVisible = bVisible; }

	void SetModel( std::string_view modelName );

	// Note: An empty name goes back to the material libraries of the model
	bool               SetMaterialOverride( std::string_view libraryName );
	const std::string& GetMaterialOverride() const { return m_MaterialOverride.GetName(); }

	// Note: Null when there is no model or it isn't loaded. Virtual so a component can give its own model
	virtual const Model* GetModel() const;

	// Note: The palette of the entity's skeleton, computed once a frame. Without a skeleton it is the one of the rest pose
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

	// Note: When it is empty, the model uses its own libraries
	ResourceRef<Material> m_MaterialOverride{ "", Material::kErrorName };

	// Note: Found when the override or the model changes, so drawing doesn't search by name
	std::vector<const MaterialEntry*> m_SubMeshOverrides;

	bool m_bVisible = true;

	MatrixPalette m_Palette;
	PoseBuffer    m_PoseBuffer;
};
