#pragma once

#include <gfx/renderer/rendererTypes.h>
#include <math/boundingBox.h>
#include <scene/componentFactory.h>

struct TransformChanged;

// The shared base of the camera types, a perspective lens seeing from its entity's transform. Each type gives its
// own near and far planes
class CameraComponent : public Component, public RenderCamera
{
	RTTI_DECLARE_DERIVED( CameraComponent, Component )
public:
	void OnAddComponent() override { RenderCamera::Register(); }
	void OnRemoveComponent() override { RenderCamera::Unregister(); }

	// Note: It moves the same whether the game advances or not
	void Editor_Update( float deltaTime ) override { Update( deltaTime ); }

	Matrix44 GetProjectionMatrix( rect canvas ) const override;
	Matrix44 GetViewMatrix() const override;

	float GetHorizontalFOV() const { return m_HorizontalFOV; }
	void  SetHorizontalFOV( float degrees ) { m_HorizontalFOV = degrees; }

	virtual float GetNearPlane() const = 0;
	virtual float GetFarPlane() const  = 0;

	// Note: The projection uses at least this near plane, and a far plane at least twice as far
	static constexpr float kMinNearPlane = 1e-4f;

protected:
	CameraComponent() = default;

	float m_HorizontalFOV = 90.0f; // deg
};

// A camera flying freely: right mouse looks around, WASD moves, Q and E go down and up
class FreeCameraComponent : public CameraComponent
{
	RTTI_DECLARE_COMP( FreeCameraComponent, CameraComponent )
public:
	FreeCameraComponent() = default;

	void OnAddComponent() override;
	void Update( float deltaTime ) override;

	void Editor_DrawInspector() override;

	float GetNearPlane() const override { return m_NearPlane; }
	void  SetNearPlane( float distance ) { m_NearPlane = distance; }
	float GetFarPlane() const override { return m_FarPlane; }
	void  SetFarPlane( float distance ) { m_FarPlane = distance; }

	float GetYaw() const { return m_Yaw; }
	float GetPitch() const { return m_Pitch; }
	void  SetRotationAngles( float yaw, float pitch );

	// Note: Shared by every free camera and not saved, the editor's Settings menu changes them
	static float GetLinearSpeed() { return m_LinearSpeed; }
	static float GetAngularSpeed() { return m_AngularSpeed; }
	static void  SetLinearSpeed( float speed ) { m_LinearSpeed = speed; }
	static void  SetAngularSpeed( float speed ) { m_AngularSpeed = speed; }

	static constexpr float kDefaultLinearSpeed  = 0.01f;
	static constexpr float kDefaultAngularSpeed = 0.2f; // deg

private:
	void OnTransformChanged( const TransformChanged& event );
	void ComputeAnglesFromRotation();
	void RecomputeRotation();

	float m_NearPlane = 0.01f;
	float m_FarPlane  = 100.0f;

	// Note: Runtime only, the saved orientation is the entity's rotation
	float m_Yaw{ 0.0f };   // deg
	float m_Pitch{ 0.0f }; // deg

	// Note: Units per frame and degrees per pixel of mouse movement
	static float m_LinearSpeed;
	static float m_AngularSpeed;
};

// A camera turning around a target point: right drag orbits, middle drag pans, the wheel zooms. Orthographic or
// perspective, both seeing the target's plane the same size
class OrbitCameraComponent : public CameraComponent
{
	RTTI_DECLARE_COMP( OrbitCameraComponent, CameraComponent )
public:
	OrbitCameraComponent() = default;

	void OnAddComponent() override;
	void Update( float deltaTime ) override;

	Matrix44 GetProjectionMatrix( rect canvas ) const override;

	const Vec3& GetTarget() const { return m_Target; }
	float       GetDistance() const { return m_Distance; }
	float       GetYaw() const { return m_Yaw; }
	float       GetPitch() const { return m_Pitch; }

	// Note: 0 yaw looks along -Z, negative pitch looks down, -90 straight down with -Z up the screen
	void SetOrbit( const Vec3& target, float distance, float yaw, float pitch );

	bool IsOrthographic() const { return m_bOrthographic; }
	void SetOrthographic( bool bOrthographic ) { m_bOrthographic = bOrthographic; }

	// Note: Half the width seen at the target, the whole orthographic view
	float GetViewHalfWidth() const;

	// Note: Follow the distance, so a close or far orbit keeps its depth precision
	float GetNearPlane() const override { return m_Distance * 0.001f; }
	float GetFarPlane() const override { return m_Distance * 100.0f; }

	void         Editor_Frame( const BoundingBox& boundingVolume );
	void         Editor_LookFrom( const Vec3& position, const Vec3& direction, float distance );
	static float Editor_GetFramingDistance( const BoundingBox& boundingVolume, float horizontalFOV );

private:
	void ApplyToOwner();

	Vec3  m_Target   = Vec3::V_Zero;
	float m_Distance = 5.0f;
	float m_Yaw      = 35.0f;  // deg
	float m_Pitch    = -25.0f; // deg

	bool m_bOrthographic = false;

	// Note: Degrees per pixel of mouse movement, and how much each wheel step brings the camera closer
	static constexpr float kOrbitSpeed = 0.3f;
	static constexpr float kZoomStep   = 0.85f;
};
