#pragma once

#include <math/matrix.h>

Matrix33 LookAt33( const Vec3& forwardDir, const Vec3& upAxis );

// Note: Asserts a positive aspect and near plane, and a far plane beyond the near one
Matrix44 Perspective( float fovRadians, float aspectRatio, float nearPlane, float farPlane );

// Note: The planes are distances along -Z
Matrix44 Orthographic( float left, float right, float bottom, float top, float nearPlane, float farPlane );
