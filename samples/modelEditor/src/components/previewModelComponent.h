#pragma once

#include <gfx/model/matrixPalette.h>
#include <gfx/model/skeleton.h>
#include <gfx/rendererTypes.h>
#include <scene/componentFactory.h>

class Model;

// Note: ModelComponent finds models by name, an edited model isn't a named resource until saved
class PreviewModelComponent : public Component, public Renderable
{
	RTTI_DECLARE_COMP( PreviewModelComponent, Component )
public:
	PreviewModelComponent() = default;

	void OnAddComponent() override;
	void OnRemoveComponent() override;

	Matrix44 GetModelMatrix() const override;
	void     Draw( const DrawContext& context ) const override;
	void     DrawShadow( const DrawContext& context, const Shader& shadowShader ) const override;
	void     DrawPick( const DrawContext& context, const Shader& pickShader ) const override;

	void SetModel( const shared<Model>& model ) { m_Model = model; }

	// Note: The editor's own skeleton, null draws the model as built
	void SetSkeleton( const Skeleton* skeleton ) { m_Skeleton = skeleton; }

private:
	void PrepareDraw() override;

	shared<Model>   m_Model;
	const Skeleton* m_Skeleton = nullptr;
	SkeletonPose    m_Pose;
};
