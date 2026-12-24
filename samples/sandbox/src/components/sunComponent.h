#pragma once

#include <app/scene/componentFactory.h>
#include <core/math/vector.h>

struct TransformChanged;

// Moves its entity like the sun over a day and a year. A DirectionalLightComponent in the same entity shines like the sun
class SunComponent : public Component
{
	RTTI_DECLARE_COMP( SunComponent, Component )
public:
	SunComponent() = default;

	void OnAddComponent() override;
	void Editor_OnPropertyChanged( std::string_view propertyName ) override;
	void Editor_DrawInspector() override;

	const Vec3& GetOrigin() const { return m_Origin; }
	void        SetOrigin( const Vec3& origin );
	float       GetDistance() const { return m_Distance; }
	void        SetDistance( float distance );
	float       GetLatitude() const { return m_Latitude; }
	void        SetLatitude( float latitude );
	float       GetDayOfYear() const { return m_DayOfYear; }
	void        SetDayOfYear( float dayOfYear );
	float       GetTime() const { return m_Time; }
	void        SetTime( float time );
	float       GetNorthAngle() const { return m_NorthAngle; }
	void        SetNorthAngle( float northAngle );

	// Note: The direction from the ground to the sun, with Y up. Y is negative when the sun is below the horizon
	static Vec3 ComputeSunDirection( float latitude, float dayOfYear, float time, float northAngle );

private:
	void OnTransformChanged( const TransformChanged& event );
	void ApplyToOwner();

	Vec3 m_Origin = Vec3::V_Zero;

	float m_Distance = 25.0f;

	// Note: Positive north of the equator
	float m_Latitude = 40.0f;

	// Note: In the north, the sun is at its highest around day 172
	float m_DayOfYear = 172.0f;

	// Note: In solar time, where the sun is at its highest at 12
	float m_Time = 15.0f;

	// Note: At 0, north is -Z and east is +X
	float m_NorthAngle = 0.0f;

	// Note: Setting the transform calls OnTransformChanged again, and this stops the loop
	bool m_bApplying = false;
};
