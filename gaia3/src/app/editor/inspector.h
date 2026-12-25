#pragma once

#include <core/math/quaternion.h>
#include <core/math/vector.h>
#include <core/system/rtti.h>

#include <functional>
#include <string>
#include <string_view>
#include <vector>

struct CollisionFlags;
struct SkeletonData;

// Widgets for Component::Editor_DrawInspector, so components can be edited without including ImGui. Each one writes the name of the value
// before it. For a widget made directly with ImGui, call PropertyLabel and give it an id that starts with ##
namespace Inspector
{
// Note: Aligns the values of a section in a column. The id of the next widget should start with ##
void PropertyLabel( const char* label );

std::string HiddenLabel( const char* label );

// Note: For a list with the bones in their order. The name goes after some spaces for each bone above it, so the list shows the hierarchy
std::string GetBoneLabel( const SkeletonData& skeletonData, u32 bone );

bool EditFloat( const char* label, float& value, float speed = 0.1f );

// Note: format is like in printf, for example "%.1f deg"
bool EditSlider( const char* label, float& value, float minValue, float maxValue, const char* format = "%.2f" );
bool EditVec3( const char* label, Vec3& value, float speed = 0.1f );

// Note: The angles that were last shown for a rotation. Many angles give the same rotation, so computing them again would make them jump
struct ShownAngles
{
	Quat rotation;
	Vec3 degrees = Vec3::V_Zero;
};
bool EditRotation( const char* label, Quat& rotation, ShownAngles& shown );
bool EditString( const char* label, std::string& value );
bool EditBool( const char* label, bool& value );

// Note: One checkbox for each axis of the world, on one line
bool EditAxes( const char* label, bool& bX, bool& bY, bool& bZ );

// Note: The None option sets an empty value
bool EditChoice( const char* label, std::string& value, const std::vector<std::string>& choices );

// Note: index is the position in names, like the value of an enum
bool EditOption( const char* label, int& index, const std::vector<const char*>& names );

// Note: Each name is one bit, and the first name is the lowest bit
bool EditFlags( const char* label, u32& flags, const std::vector<std::string>& names );

// Note: Each type has one response, and choosing one replaces the last. A type without a response is ignored
bool EditCollisionFlags( CollisionFlags& flags );

// Note: The names for which isDisabledFn returns true are gray and can't be chosen
bool EditResource( const char* label, u64 resourceTypeId, std::string& resourceName, const std::function<bool( std::string_view )>& isDisabledFn = nullptr );

// Note: Chooses the widget from the type of the JSON value that the property is saved as
bool EditProperty( void* instance, const rtti::PropertyInfo& property );

void ShowNote( const char* text );

// Note: True when it is pressed
bool ShowButton( const char* label );

// Note: Also works for depth textures that are set to compare, like the shadow map
void ShowDepthTexture( u32 textureId, float maxSize );
} // namespace Inspector
