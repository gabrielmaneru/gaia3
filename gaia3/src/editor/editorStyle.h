#pragma once

#include <core/types.h>
#include <gfx/color.h>

#include <imgui.h>

#include <string_view>

// Note: The editor's look: its colours, for editors that draw their own widgets in the shared style, and the setup
// that applies them to ImGui. Needs ImGui, so only editor code includes it
namespace EditorStyle
{
// Note: From 0xRRGGBB, or 0xRRGGBBAA with alpha last
constexpr ImVec4 RGBColor( u32 hex, float alpha = 1.0f )
{
	return ImVec4( ( ( hex >> 16 ) & 0xFF ) / 255.0f, ( ( hex >> 8 ) & 0xFF ) / 255.0f, ( hex & 0xFF ) / 255.0f, alpha );
}

constexpr ImVec4 RGBAColor( u32 hex )
{
	return RGBColor( hex >> 8, ( hex & 0xFF ) / 255.0f );
}

constexpr ImVec4 kColorPanel         = RGBColor( 0x333333 );
constexpr ImVec4 kColorStrip         = RGBColor( 0x232323 );
constexpr ImVec4 kColorField         = RGBColor( 0x262626 );
constexpr ImVec4 kColorFieldHovered  = RGBColor( 0x2E2E2E );
constexpr ImVec4 kColorControl       = RGBColor( 0x454545 );
constexpr ImVec4 kColorControlHover  = RGBColor( 0x525252 );
constexpr ImVec4 kColorControlActive = RGBColor( 0x5E5E5E );
constexpr ImVec4 kColorBorder        = RGBColor( 0x1A1A1A );
constexpr ImVec4 kColorAccent        = RGBColor( 0x2C5D87 );
constexpr ImVec4 kColorAccentHover   = RGBColor( 0x3A76AB );
constexpr ImVec4 kColorAccentBright  = RGBColor( 0x4C9BE0 );
constexpr ImVec4 kColorText          = RGBColor( 0xD4D4D4 );
constexpr ImVec4 kColorTextDisabled  = RGBColor( 0x7E7E7E );
constexpr ImVec4 kColorInvisible     = RGBColor( 0x000000, 0.0f );

// Note: A style colour for code that draws outside ImGui, like debug shapes
inline Color ToColor( const ImVec4& color )
{
	return Color( color.x, color.y, color.z, color.w );
}

// Note: Right clicking empty space of a window, not one of its items
constexpr ImGuiPopupFlags kEmptySpaceContextMenu = ImGuiPopupFlags_MouseButtonRight | ImGuiPopupFlags_NoOpenOverItems;

// Note: Collapsing headers share their colour with selected rows, which should be the only blue in the panels, so
// headers are drawn grey between these two calls
inline void PushGreyHeaders()
{
	ImGui::PushStyleColor( ImGuiCol_Header, kColorControl );
	ImGui::PushStyleColor( ImGuiCol_HeaderHovered, kColorControlHover );
	ImGui::PushStyleColor( ImGuiCol_HeaderActive, kColorControlActive );
}

inline void PopGreyHeaders()
{
	ImGui::PopStyleColor( 3 );
}

// Note: Neutral greys with one blue accent, like the Unity and Unreal editors. The sizes are for a 100% display, the
// shell scales them to the display afterwards
void ApplyEditorStyle();

// Note: The editor's font from the common assets' fonts folder, or ImGui's default one when it is missing
void LoadEditorFont( std::string_view commonPath );
} // namespace EditorStyle
