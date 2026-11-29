#pragma once

#include <gfx/rendererTypes.h>
#include <scene/componentFactory.h>
#include <system/resourceRef.h>

#include <string>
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

	// Note: Plays the animation, moving the model's pose on by the frame time
	void Update() override;

	void DrawInspector() override;

	Matrix44 GetModelMatrix() const override;

	// Note: A different model clears the material override
	void SetModel( std::string_view modelName );

	// Note: An empty name goes back to the model's own material libraries
	bool SetMaterialOverride( std::string_view libraryName );

	// Note: Plays the model's clip with that name from its start, an empty name shows the model at rest
	void SetAnimation( std::string_view clipName );
	void SetLoopAnimation( bool bLoop ) { m_bLoopAnimation = bLoop; }
	void SetAnimationSpeed( float speed ) { m_AnimationSpeed = speed; }

	// Note: Seconds into the clip
	double GetAnimationTime() const { return m_AnimationTime; }

private:
	void Draw( const DrawContext& context ) const override;
	void DrawShadow( const DrawContext& context, const Shader& shadowShader ) const override;
	void DrawPick( const DrawContext& context, const Shader& pickShader ) const override;
	void ResolveResources();

	ResourceRef<Model> m_Model;

	// Note: A material library used instead of the model's own, each sub-mesh finds its material name in it. Empty
	// uses the model's own libraries
	ResourceRef<Material> m_MaterialOverride;

	// Note: The override library's material for each sub-mesh, in sub-mesh order, looked up once when the override or
	// the model changes so drawing doesn't search by name. Empty when there is no override
	std::vector<const MaterialEntry*> m_SubMeshOverrides;

	// Note: The clip of the model that plays, by name, none shows it at rest. A clip that doesn't loop stops at its end.
	// Speed 2 plays twice as fast, and a negative speed backwards
	std::string m_Animation;
	bool        m_bLoopAnimation = true;
	float       m_AnimationSpeed = 1.0f;

	double                m_AnimationTime = 0.0;
	std::vector<Matrix44> m_NodeMatrices;
	std::vector<Matrix44> m_Pose;
};
