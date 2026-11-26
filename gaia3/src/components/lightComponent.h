#pragma once

#include <gfx/color.h>
#include <gfx/rendererTypes.h>
#include <scene/componentFactory.h>

// Note: What every light shares, its colour, intensity and joining the renderer. It isn't a component on its own,
// the light types derive from it and list m_Color and m_Intensity among their RTTI properties
class LightComponent : public Component, public RenderLight
{
public:
	void OnAddComponent() override { RenderLight::Register(); }
	void OnRemoveComponent() override { RenderLight::Unregister(); }

	Color GetColor() const { return m_Color; }
	void  SetColor( const Color& color ) { m_Color = color; }
	float GetIntensity() const { return m_Intensity; }
	void  SetIntensity( float intensity ) { m_Intensity = intensity; }

protected:
	// Note: Only the light types can be created, this is their shared base
	LightComponent() = default;

	Color m_Color     = Color::V_White;
	float m_Intensity = 1.0f;
};

// Note: A faraway light like the sun, it shines along its entity's forward direction (-Z) from everywhere. Its shadow
// map covers a box that starts at its entity, ShadowSize wide and tall across the light, and runs ShadowDepth along
// it, so shadows stay put whatever the camera does. A smaller box gives sharper shadows over less of the level
class DirectionalLightComponent : public LightComponent
{
	RTTI_DECLARE_COMP( DirectionalLightComponent, LightComponent )
public:
	DirectionalLightComponent() = default;

	LightParameters GetLightParameters() const override;

	// Note: Shows its shadow map under the properties, or why it has none
	void DrawInspector() override;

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

// Note: A light at its entity's position shining every way, fading out to nothing at its range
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
