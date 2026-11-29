#pragma once

#include <math/vector.h>
#include <system/rtti.h>

#include <functional>
#include <string>
#include <string_view>
#include <vector>

// Note: Widgets for Component::DrawInspector, so components can edit values without depending on ImGui. Every editor
// of gaia3 and its samples writes a value's name before it, through PropertyLabel, so a widget drawn with ImGui
// directly gets PropertyLabel and a ## id rather than ImGui's label after the value
namespace Inspector
{
// Note: Writes label on the left and has the next widget fill the rest of the line from the value column, a share of
// the width there is, so the values of one section line up whatever their labels. A label too long for the column
// pushes its value along. The widget gets no label of its own, give it an id starting with ##
void PropertyLabel( const char* label );

// Note: The id for a widget after PropertyLabel, label hidden behind ##
std::string HiddenLabel( const char* label );

bool EditFloat( const char* label, float& value, float speed = 0.1f );

// Note: A slider that keeps the value between minValue and maxValue, format is printf style like "%.1f deg"
bool EditSlider( const char* label, float& value, float minValue, float maxValue, const char* format = "%.2f" );
bool EditVec3( const char* label, Vec3& value, float speed = 0.1f );
bool EditString( const char* label, std::string& value );
bool EditBool( const char* label, bool& value );

// Note: A dropdown of choices plus None, which is an empty value
bool EditChoice( const char* label, std::string& value, const std::vector<std::string>& choices );

// Note: A dropdown of every resource of that type plus None, names that isDisabled returns true for are greyed out
bool EditResource( const char* label, u64 resourceTypeId, std::string& resourceName, const std::function<bool( std::string_view )>& isDisabled = nullptr );

// Note: Picks the editor from the property's serialized shape, and returns true once the new value is applied
bool EditProperty( void* instance, const rtti::PropertyInfo& property );

// Note: Greyed-out text, for notes about a component rather than values to edit
void ShowNote( const char* text );

// Note: Shows a square depth texture in grey, black near and white far, at most maxSize wide. It works for depth
// textures that compare, like the shadow map, which turns comparing off only while it is drawn
void ShowDepthTexture( u32 textureId, float maxSize );
} // namespace Inspector
