#include "cameraComponent.h"

#include <app/app.h>
#include <app/editor/inspector.h>
#include <app/scene/componentFactory.h>
#include <app/scene/entity.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/platform/input.h>

#include <math.h>

RTTI_DEFINE_TYPE( CameraComponent,
                  RTTI_PROPERTY( m_HorizontalFOV ) )

RTTI_DEFINE_COMP( FreeCameraComponent,
                  RTTI_PROPERTY( m_NearPlane ),
                  RTTI_PROPERTY( m_FarPlane ) )

RTTI_DEFINE_COMP( OrbitCameraComponent,
                  RTTI_PROPERTY( m_Target ),
                  RTTI_PROPERTY( m_Distance ),
                  RTTI_PROPERTY( m_Yaw ),
                  RTTI_PROPERTY( m_Pitch ),
                  RTTI_PROPERTY( m_bOrthographic ) )

void CameraComponent::OnAddComponent()
{
	App::GetRenderer().RegisterCamera( *this );
}

void CameraComponent::OnRemoveComponent()
{
	App::GetRenderer().UnregisterCamera( *this );
}

Matrix44 CameraComponent::GetProjectionMatrix( rect canvas ) const
{
	const float aspectRatio          = static_cast<float>( canvas.x ) / static_cast<float>( canvas.y );
	const float horizontalFovRadians = ToRadians( m_HorizontalFOV );
	const float verticalFovRadians   = 2.0f * atanf( tanf( horizontalFovRadians * 0.5f ) / aspectRatio );

	// Note: The inspector accepts any number for the planes, so they are limited to values that MakePerspective accepts
	const float nearPlane = Max( GetNearPlane(), kMinNearPlane );
	const float farPlane  = Max( GetFarPlane(), nearPlane * 2.0f );
	return MakePerspective( verticalFovRadians, aspectRatio, nearPlane, farPlane );
}

Matrix44 CameraComponent::GetViewMatrix() const
{
	// Note: Leaves out the entity's scale, which doesn't change what a camera sees
	const Entity* owner = GetOwner();
	return GetMatrix44FromScaledTransform( Inverse( ScaledTransform( owner->GetPosition(), owner->GetRotation(), Vec3::V_One ) ) );
}

float FreeCameraComponent::m_LinearSpeed  = FreeCameraComponent::kDefaultLinearSpeed;
float FreeCameraComponent::m_AngularSpeed = FreeCameraComponent::kDefaultAngularSpeed;

void FreeCameraComponent::OnAddComponent()
{
	CameraComponent::OnAddComponent();
	Subscribe( GetOwner(), &FreeCameraComponent::OnTransformChanged );
	ComputeAnglesFromRotation();
}

void FreeCameraComponent::Update( float deltaTime )
{
	if( Input::IsMouseButtonDown( eInputMouseButtons::RIGHT ) )
	{
		if( Input::IsMouseMoving() )
		{
			const float mouseDeltaX = Input::GetMouseDeltaX();
			const float mouseDeltaY = Input::GetMouseDeltaY();

			SetRotationAngles( m_Yaw + mouseDeltaX * GetAngularSpeed(), m_Pitch + mouseDeltaY * GetAngularSpeed() );
		}

		{
			const Quat rot = GetOwner()->GetRotation();

			const Vec3 front = rot.Rotate( Vec3::V_Front );
			const Vec3 right = rot.Rotate( Vec3::V_Right );
			const Vec3 up    = rot.Rotate( Vec3::V_Up );

			Vec3 moveDir = Vec3::V_Zero;
			if( Input::IsKeyDown( eInputKeys::W ) )
				moveDir += front;
			if( Input::IsKeyDown( eInputKeys::S ) )
				moveDir -= front;
			if( Input::IsKeyDown( eInputKeys::D ) )
				moveDir += right;
			if( Input::IsKeyDown( eInputKeys::A ) )
				moveDir -= right;
			if( Input::IsKeyDown( eInputKeys::E ) )
				moveDir += up;
			if( Input::IsKeyDown( eInputKeys::Q ) )
				moveDir -= up;

			if( moveDir != Vec3::V_Zero )
			{
				moveDir.Normalize();

				const float  shiftMult = Input::IsKeyDown( eInputKeys::LEFT_SHIFT ) ? 5.0f : 1.0f;
				const Scalar linearSpeed( GetLinearSpeed() * shiftMult );
				GetOwner()->SetPosition( GetOwner()->GetPosition() + ( moveDir * linearSpeed ) );
			}
		}
	}
}

void FreeCameraComponent::Editor_DrawInspector()
{
	float yaw   = m_Yaw;
	float pitch = m_Pitch;

	const bool bYawChanged   = Inspector::EditFloat( "Yaw", yaw, 0.5f );
	const bool bPitchChanged = Inspector::EditFloat( "Pitch", pitch, 0.5f );
	if( bYawChanged || bPitchChanged )
	{
		SetRotationAngles( yaw, pitch );
	}

	Component::Editor_DrawInspector();
}

void FreeCameraComponent::OnTransformChanged( const TransformChanged& event )
{
	ComputeAnglesFromRotation();
}

void FreeCameraComponent::SetRotationAngles( float yaw, float pitch )
{
	m_Yaw   = yaw;
	m_Pitch = Clamp( pitch, -89.0f, 89.0f );

	RecomputeRotation();
}

void FreeCameraComponent::ComputeAnglesFromRotation()
{
	// Note: Doesn't change the entity's rotation, so a saved camera keeps it exactly until the user moves it
	const Vec3 front = Normalize( GetOwner()->GetRotation() ).Rotate( Vec3::V_Front );

	m_Yaw   = ToDegrees( atan2f( front.z, front.x ) );
	m_Pitch = Clamp( ToDegrees( asinf( Clamp( front.y, -1.0f, 1.0f ) ) ), -89.0f, 89.0f );
}

void FreeCameraComponent::RecomputeRotation()
{
	const float cosYaw   = cosf( ToRadians( m_Yaw ) );
	const float sinYaw   = sinf( ToRadians( m_Yaw ) );
	const float cosPitch = cosf( ToRadians( m_Pitch ) );
	const float sinPitch = sinf( ToRadians( m_Pitch ) );

	const Vec3 front = Normalize( Vec3( cosYaw * cosPitch, sinPitch, sinYaw * cosPitch ) );
	const Vec3 right = Normalize( Cross( front, Vec3::V_Up ) );
	const Vec3 up    = Normalize( Cross( right, front ) );

	GetOwner()->SetRotation( MakeLookAtQuat( front, up ) );
}

void OrbitCameraComponent::OnAddComponent()
{
	CameraComponent::OnAddComponent();
	ApplyToOwner();
}

void OrbitCameraComponent::Update( float deltaTime )
{
	if( Input::IsMouseButtonDown( eInputMouseButtons::RIGHT ) )
	{
		m_Yaw -= Input::GetMouseDeltaX() * kOrbitSpeed;
		m_Pitch = Clamp( m_Pitch + Input::GetMouseDeltaY() * kOrbitSpeed, -90.0f, 90.0f );
	}

	// Note: Moves at the speed that keeps the target under the mouse
	if( Input::IsMouseButtonDown( eInputMouseButtons::MIDDLE ) )
	{
		const Quat  rotation = GetOwner()->GetRotation();
		const float speed    = m_Distance * 0.0015f;
		m_Target -= rotation.Rotate( Vec3::V_Right ) * Scalar( Input::GetMouseDeltaX() * speed );
		m_Target -= rotation.Rotate( Vec3::V_Up ) * Scalar( Input::GetMouseDeltaY() * speed );
	}

	const float wheel = Input::GetMouseWheel();
	if( wheel != 0.0f )
	{
		m_Distance = Max( m_Distance * powf( kZoomStep, wheel ), 0.001f );
	}

	ApplyToOwner();
}

Matrix44 OrbitCameraComponent::GetProjectionMatrix( rect canvas ) const
{
	if( !m_bOrthographic )
		return CameraComponent::GetProjectionMatrix( canvas );

	// Note: Sees as far behind the camera as in front. Zooming in moves the camera closer, and this way it never cuts the model
	const float halfWidth  = GetViewHalfWidth();
	const float halfHeight = halfWidth * static_cast<float>( canvas.y ) / static_cast<float>( canvas.x );
	const float depth      = Max( GetFarPlane(), kMinNearPlane );
	return MakeOrthographic( -halfWidth, halfWidth, -halfHeight, halfHeight, -depth, depth );
}

float OrbitCameraComponent::GetViewHalfWidth() const
{
	return m_Distance * tanf( ToRadians( m_HorizontalFOV * 0.5f ) );
}

void OrbitCameraComponent::Editor_Frame( const BoundingBox& boundingVolume )
{
	if( boundingVolume.IsEmpty() )
		return;

	m_Target   = boundingVolume.GetCenter();
	m_Distance = Editor_GetFramingDistance( boundingVolume, m_HorizontalFOV );

	ApplyToOwner();
}

void OrbitCameraComponent::Editor_LookFrom( const Vec3& position, const Vec3& direction, float distance )
{
	const Vec3 look = NormalizeSafe( direction, Vec3::V_Front );
	m_Pitch         = Clamp( ToDegrees( asinf( Clamp( look.y, -1.0f, 1.0f ) ) ), -90.0f, 90.0f );
	m_Yaw           = ToDegrees( atan2f( -look.x, -look.z ) );
	m_Distance      = Max( distance, 0.001f );

	// Note: The target goes in front along the clamped direction, so the camera stays exactly at position
	m_Target = position + MakeDirection( m_Yaw, m_Pitch ) * Scalar( m_Distance );

	ApplyToOwner();
}

float OrbitCameraComponent::Editor_GetFramingDistance( const BoundingBox& boundingVolume, float horizontalFOV )
{
	// Note: Uses the vertical view, which is the narrower one in a viewport of about 16 by 10
	const float radius       = Max( boundingVolume.GetRadius(), 0.001f );
	const float halfVertical = atanf( tanf( ToRadians( horizontalFOV * 0.5f ) ) / 1.6f );
	return radius / sinf( halfVertical ) * 1.05f;
}

void OrbitCameraComponent::SetOrbit( const Vec3& target, float distance, float yaw, float pitch )
{
	m_Target   = target;
	m_Distance = Max( distance, 0.001f );
	m_Yaw      = yaw;
	m_Pitch    = Clamp( pitch, -90.0f, 90.0f );

	ApplyToOwner();
}

void OrbitCameraComponent::ApplyToOwner()
{
	if( !HasOwner() )
		return;

	// Note: Up tilts back as the camera looks down, so it is still valid when looking straight down
	const float pitch         = ToRadians( m_Pitch );
	const Vec3  ahead         = MakeDirection( m_Yaw, 0.0f );
	const Vec3  up            = Vec3::V_Up * Scalar( cosf( pitch ) ) - ahead * Scalar( sinf( pitch ) );
	const Vec3  lookDirection = MakeDirection( m_Yaw, m_Pitch );
	GetOwner()->SetPosition( m_Target - lookDirection * Scalar( m_Distance ) );
	GetOwner()->SetRotation( MakeLookAtQuat( lookDirection, up ) );
}
