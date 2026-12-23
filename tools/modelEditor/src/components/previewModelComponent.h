#pragma once

#include <app/scene/componentFactory.h>
#include <core/gfx/poseBuffer.h>
#include <core/gfx/renderer/rendererTypes.h>
#include <core/model/matrixPalette.h>
#include <core/model/skeleton.h>

#include <vector>

class Model;
struct MaterialEntry;

// Note: ModelComponent finds models by name, an edited model isn't a named resource until saved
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

	// Note: The editor's own skeleton, null draws the model as built
	void SetSkeleton( const Skeleton* skeleton ) { m_Skeleton = skeleton; }

	// Note: One per sub-mesh of the model, in order, hidden ones aren't drawn, shadowed or picked
	void SetHiddenSubMeshes( std::vector<bool> bHidden ) { m_bHiddenSubMeshes = std::move( bHidden ); }

private:
	// Note: Empty, the model's own materials, when nothing is hidden
	std::vector<const MaterialEntry*> GetShownMaterials() const;

	void PrepareDraw() override;

	shared<Model>   m_Model;
	const Skeleton* m_Skeleton = nullptr;
	MatrixPalette   m_Palette;
	PoseBuffer      m_PoseBuffer;

	std::vector<bool> m_bHiddenSubMeshes;
};
