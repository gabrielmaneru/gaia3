#pragma once

#include <core/system/types.h>
#include <core/utils/color.h>

#include <imgui.h>

#include <string_view>

// The colors and styles of the editors. It needs ImGui, so only editor code can include it
namespace EditorStyle
{
// Note: From 0xRRGGBB. The other function takes 0xRRGGBBAA
constexpr ImVec4 RGBColor( u32 hex, float alpha = 1.0f )
{
	return ImVec4( ( ( hex >> 16 ) & 0xFF ) / 255.0f, ( ( hex >> 8 ) & 0xFF ) / 255.0f, ( hex & 0xFF ) / 255.0f, alpha );
}

constexpr ImVec4 RGBAColor( u32 hex )
{
	return RGBColor( hex >> 8, ( hex & 0xFF ) / 255.0f );
}

constexpr ImVec4 WithAlpha( const ImVec4& color, float alpha )
{
	return ImVec4( color.x, color.y, color.z, alpha );
}

constexpr ImVec4 kColorPanel         = RGBColor( 0x333333 );
constexpr ImVec4 kColorStrip         = RGBColor( 0x232323 );
constexpr ImVec4 kColorStripHovered  = RGBColor( 0x3A3A3A );
constexpr ImVec4 kColorField         = RGBColor( 0x262626 );
constexpr ImVec4 kColorFieldHovered  = RGBColor( 0x2E2E2E );
constexpr ImVec4 kColorControl       = RGBColor( 0x454545 );
constexpr ImVec4 kColorControlHover  = RGBColor( 0x525252 );
constexpr ImVec4 kColorControlActive = RGBColor( 0x5E5E5E );
constexpr ImVec4 kColorBorder        = RGBColor( 0x1A1A1A );
constexpr ImVec4 kColorAccent        = RGBColor( 0x2C5D87 );
constexpr ImVec4 kColorAccentHover   = RGBColor( 0x3A76AB );
constexpr ImVec4 kColorAccentBright  = RGBColor( 0x4C9BE0 );
constexpr ImVec4 kColorOrange        = RGBColor( 0xF08A24 );
constexpr ImVec4 kColorText          = RGBColor( 0xD4D4D4 );
constexpr ImVec4 kColorTextBright    = RGBColor( 0xE6E6E6 );
constexpr ImVec4 kColorTextDisabled  = RGBColor( 0x7E7E7E );
constexpr ImVec4 kColorInvisible     = RGBColor( 0x000000, 0.0f );

// Note: The colors that Blender uses for X, Y and Z
constexpr ImVec4 kColorAxisX = RGBColor( 0xEB5555 );
constexpr ImVec4 kColorAxisY = RGBColor( 0x6ECD5F );
constexpr ImVec4 kColorAxisZ = RGBColor( 0x5A8CF5 );

inline Color ToColor( const ImVec4& color )
{
	return Color( color.x, color.y, color.z, color.w );
}

constexpr ImGuiPopupFlags kEmptySpaceContextMenu = ImGuiPopupFlags_MouseButtonRight | ImGuiPopupFlags_NoOpenOverItems;

// Note: By default headers have the blue of the selected rows, which should be the only blue thing in the panels
inline void PushGrayHeaders()
{
	ImGui::PushStyleColor( ImGuiCol_Header, kColorControl );
	ImGui::PushStyleColor( ImGuiCol_HeaderHovered, kColorControlHover );
	ImGui::PushStyleColor( ImGuiCol_HeaderActive, kColorControlActive );
}

inline void PopGrayHeaders()
{
	ImGui::PopStyleColor( 3 );
}

// Note: For the buttons and lists over the Viewport. They are see-through, so the game can be seen behind them
void PushToolbarStyle( float displayScale );
void PopToolbarStyle();

// Note: The sizes are for a display at 100%, and EditorShell scales them later
void ApplyEditorStyle();

// Note: Uses the default font of ImGui when the file doesn't exist
void LoadEditorFont( std::string_view commonPath );
} // namespace EditorStyle
