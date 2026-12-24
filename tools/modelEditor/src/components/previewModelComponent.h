#pragma once

#include <app/scene/componentFactory.h>
#include <core/gfx/poseBuffer.h>
#include <core/gfx/renderer/rendererTypes.h>
#include <core/model/matrixPalette.h>
#include <core/model/skeleton.h>

#include <vector>

class Model;
struct MaterialEntry;

// Note: Draws the edited model. ModelComponent can't, as it finds models by name and this one isn't a resource
class PreviewModelComponent : public Component, public Renderable
{
	RTTI_DECLARE_COMP( PreviewModelComponent, Component )
public:
	PreviewModelComponent() = default;

	void OnAddComponent() override;
	void OnRemoveComponent() override;

	Matrix44    GetModelMatrix() const override;
	BoundingBox GetWorldBoundingBox() const override;
	bool        RaycastWorld( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle ) const override;
	void        GatherDrawables( DrawableWriter& writer ) const override;
	void        Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass ) const override;
	void        Editor_DrawPick( const DrawContext& context, const Shader& pickShader ) const override;

	void SetModel( const shared<Model>& model ) { m_Model = model; }

	// Note: The skeleton belongs to the editor. Without one, the model is drawn in its rest pose
	void SetSkeleton( const Skeleton* skeleton ) { m_Skeleton = skeleton; }

	// Note: One value for each sub-mesh of the model, in order. Hidden sub-meshes aren't drawn, cast no shadow and can't be clicked
	void SetHiddenSubMeshes( std::vector<bool> bHidden ) { m_bHiddenSubMeshes = std::move( bHidden ); }

private:
	// Note: Empty when nothing is hidden, and then the model uses its own materials
	std::vector<const MaterialEntry*> GetShownMaterials() const;

	void PrepareDraw() override;

	shared<Model>   m_Model;
	const Skeleton* m_Skeleton = nullptr;
	MatrixPalette   m_Palette;
	PoseBuffer      m_PoseBuffer;

	std::vector<bool> m_bHiddenSubMeshes;
};
