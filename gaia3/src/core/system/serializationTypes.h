#pragma once

struct Vec2;
struct Vec3;
struct Vec4;
struct Quat;
struct Matrix33;
struct Matrix44;
struct RigidTransform;
struct ScaledTransform;
struct Color;
namespace Json
{
class Value;
}

namespace rtti
{

bool ValueToJson( const Vec2& value, Json::Value& outValue );
bool ValueFromJson( const Json::Value& inValue, Vec2& outValue );

bool ValueToJson( const Vec3& value, Json::Value& outValue );
bool ValueFromJson( const Json::Value& inValue, Vec3& outValue );

bool ValueToJson( const Vec4& value, Json::Value& outValue );
bool ValueFromJson( const Json::Value& inValue, Vec4& outValue );

bool ValueToJson( const Quat& value, Json::Value& outValue );
bool ValueFromJson( const Json::Value& inValue, Quat& outValue );

bool ValueToJson( const Matrix33& value, Json::Value& outValue );
bool ValueFromJson( const Json::Value& inValue, Matrix33& outValue );

bool ValueToJson( const Matrix44& value, Json::Value& outValue );
bool ValueFromJson( const Json::Value& inValue, Matrix44& outValue );

bool ValueToJson( const RigidTransform& value, Json::Value& outValue );
bool ValueFromJson( const Json::Value& inValue, RigidTransform& outValue );

bool ValueToJson( const ScaledTransform& value, Json::Value& outValue );
bool ValueFromJson( const Json::Value& inValue, ScaledTransform& outValue );

// Note: The alpha can be missing, and then it is opaque
bool ValueToJson( const Color& value, Json::Value& outValue );
bool ValueFromJson( const Json::Value& inValue, Color& outValue );

} // namespace rtti
