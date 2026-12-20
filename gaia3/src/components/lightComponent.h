#pragma once

#include <gfx/color.h>
#include <gfx/renderer/rendererTypes.h>
#include <scene/componentFactory.h>

// The shared base of the light types
class LightComponent : public Component, public RenderLight
{
	RTTI_DECLARE_DERIVED( LightComponent, Component )
public:
	void OnAddComponent() override { RenderLight::Register(); }
	void OnRemoveComponent() override { RenderLight::Unregister(); }

	Color GetColor() const { return m_Color; }
	void  SetColor( const Color& color ) { m_Color = color; }
	float GetIntensity() const { return m_Intensity; }
	void  SetIntensity( float intensity ) { m_Intensity = intensity; }

protected:
	LightComponent() = default;

	Color m_Color     = Color::V_White;
	float m_Intensity = 1.0f;
};

// A faraway light like the sun, shining along its entity's -Z
class DirectionalLightComponent : public LightComponent
{
	RTTI_DECLARE_COMP( DirectionalLightComponent, LightComponent )
public:
	DirectionalLightComponent() = default;

	LightParameters GetLightParameters() const override;

	void Editor_DrawInspector() override;

	// Note: Only the first directional light that casts shadows gets them, see Renderer::FindShadowLight
	bool GetCastShadows() const { return m_bCastShadows; }
	void SetCastShadows( bool bCastShadows ) { m_bCastShadows = bCastShadows; }

	float GetShadowSize() const { return m_ShadowSize; }
	void  SetShadowSize( float size ) { m_ShadowSize = size; }
	float GetShadowDepth() const { return m_ShadowDepth; }
	void  SetShadowDepth( float depth ) { m_ShadowDepth = depth; }

private:
	bool  m_bCastShadows = true;
	float m_ShadowSize   = 50.0f;
	float m_ShadowDepth  = 50.0f;
};

class PointLightComponent : public LightComponent
{
	RTTI_DECLARE_COMP( PointLightComponent, LightComponent )
public:
	PointLightComponent() = default;

	LightParameters GetLightParameters() const override;

	float GetRange() const { return m_Range; }
	void  SetRange( float range ) { m_Range = range; }

private:
	float m_Range = 10.0f;
};
