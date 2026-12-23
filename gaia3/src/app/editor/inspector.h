#pragma once

#include <core/math/quaternion.h>
#include <core/math/vector.h>
#include <core/system/rtti.h>

#include <functional>
#include <string>
#include <string_view>
#include <vector>

struct CollisionFlags;

// Widgets for Component::Editor_DrawInspector, so components edit values without depending on ImGui. Each writes the
// value's name before it, a widget drawn with ImGui directly does the same with PropertyLabel and a ## id
namespace Inspector
{
// Note: Values of one section line up in a column, give the next widget an id starting with ##
void PropertyLabel( const char* label );

std::string HiddenLabel( const char* label );

bool EditFloat( const char* label, float& value, float speed = 0.1f );

// Note: format is printf style, like "%.1f deg"
bool EditSlider( const char* label, float& value, float minValue, float maxValue, const char* format = "%.2f" );
bool EditVec3( const char* label, Vec3& value, float speed = 0.1f );

// Note: The degrees last shown for a rotation. A rotation has many, so finding them again would make them jump while editing
struct ShownAngles
{
	Quat rotation;
	Vec3 degrees = Vec3::V_Zero;
};
bool EditRotation( const char* label, Quat& rotation, ShownAngles& shown );
bool EditString( const char* label, std::string& value );
bool EditBool( const char* label, bool& value );

// Note: A checkbox for each axis of the world, in one line
bool EditAxes( const char* label, bool& bX, bool& bY, bool& bZ );

// Note: None is an empty value
bool EditChoice( const char* label, std::string& value, const std::vector<std::string>& choices );

// Note: One of names by its index, like an enum's value
bool EditOption( const char* label, int& index, const std::vector<const char*>& names );

// Note: Any of names, one bit each, the first one the lowest
bool EditFlags( const char* label, u32& flags, const std::vector<std::string>& names );

// Note: A type moves from one response to the other, and is ignored in neither
bool EditCollisionFlags( CollisionFlags& flags );

// Note: Names isDisabledFn returns true for are grayed out
bool EditResource( const char* label, u64 resourceTypeId, std::string& resourceName, const std::function<bool( std::string_view )>& isDisabledFn = nullptr );

// Note: Picks the widget from the property's serialized shape
bool EditProperty( void* instance, const rtti::PropertyInfo& property );

void ShowNote( const char* text );

// Note: Works for depth textures that compare, like the shadow map
void ShowDepthTexture( u32 textureId, float maxSize );
} // namespace Inspector
