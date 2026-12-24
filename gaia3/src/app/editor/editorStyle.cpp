#include "editorStyle.h"

#include <core/system/log.h>

#include <filesystem>

void EditorStyle::ApplyEditorStyle()
{
	ImGui::StyleColorsDark();

	ImGuiStyle& style = ImGui::GetStyle();

	style.WindowPadding      = ImVec2( 8.0f, 8.0f );
	style.WindowRounding     = 0.0f;
	style.WindowBorderSize   = 1.0f;
	style.PopupRounding      = 3.0f;
	style.PopupBorderSize    = 1.0f;
	style.FramePadding       = ImVec2( 6.0f, 3.0f );
	style.FrameRounding      = 2.0f;
	style.FrameBorderSize    = 1.0f;
	style.ItemSpacing        = ImVec2( 6.0f, 4.0f );
	style.ItemInnerSpacing   = ImVec2( 4.0f, 4.0f );
	style.IndentSpacing      = 14.0f;
	style.ScrollbarSize      = 12.0f;
	style.ScrollbarRounding  = 2.0f;
	style.GrabRounding       = 2.0f;
	style.TabRounding        = 2.0f;
	style.TabBarOverlineSize = 2.0f;

	ImVec4* colors = style.Colors;

	colors[ImGuiCol_Text]         = kColorText;
	colors[ImGuiCol_TextDisabled] = kColorTextDisabled;
	colors[ImGuiCol_WindowBg]     = kColorPanel;
	colors[ImGuiCol_PopupBg]      = kColorStrip;
	colors[ImGuiCol_Border]       = kColorBorder;

	colors[ImGuiCol_FrameBg]        = kColorField;
	colors[ImGuiCol_FrameBgHovered] = kColorFieldHovered;
	colors[ImGuiCol_FrameBgActive]  = kColorField;

	colors[ImGuiCol_TitleBg]          = kColorStrip;
	colors[ImGuiCol_TitleBgActive]    = kColorStrip;
	colors[ImGuiCol_TitleBgCollapsed] = kColorStrip;
	colors[ImGuiCol_MenuBarBg]        = kColorStrip;

	colors[ImGuiCol_ScrollbarBg]          = kColorField;
	colors[ImGuiCol_ScrollbarGrab]        = kColorControl;
	colors[ImGuiCol_ScrollbarGrabHovered] = kColorControlHover;
	colors[ImGuiCol_ScrollbarGrabActive]  = kColorControlActive;

	colors[ImGuiCol_CheckMark]        = kColorAccentBright;
	colors[ImGuiCol_SliderGrab]       = kColorControlActive;
	colors[ImGuiCol_SliderGrabActive] = kColorAccentBright;

	colors[ImGuiCol_Button]        = kColorControl;
	colors[ImGuiCol_ButtonHovered] = kColorControlHover;
	colors[ImGuiCol_ButtonActive]  = kColorControlActive;

	colors[ImGuiCol_Header]        = kColorAccent;
	colors[ImGuiCol_HeaderHovered] = kColorAccentHover;
	colors[ImGuiCol_HeaderActive]  = kColorAccentHover;

	colors[ImGuiCol_Separator]        = kColorBorder;
	colors[ImGuiCol_SeparatorHovered] = kColorAccentHover;
	colors[ImGuiCol_SeparatorActive]  = kColorAccentBright;

	colors[ImGuiCol_ResizeGrip]        = kColorInvisible;
	colors[ImGuiCol_ResizeGripHovered] = kColorAccentHover;
	colors[ImGuiCol_ResizeGripActive]  = kColorAccentBright;

	colors[ImGuiCol_Tab]                       = kColorStrip;
	colors[ImGuiCol_TabHovered]                = kColorControl;
	colors[ImGuiCol_TabSelected]               = kColorPanel;
	colors[ImGuiCol_TabSelectedOverline]       = kColorAccentBright;
	colors[ImGuiCol_TabDimmed]                 = kColorStrip;
	colors[ImGuiCol_TabDimmedSelected]         = kColorPanel;
	colors[ImGuiCol_TabDimmedSelectedOverline] = kColorInvisible;

	colors[ImGuiCol_DockingPreview] = WithAlpha( kColorAccentBright, 0.5f );
	colors[ImGuiCol_DockingEmptyBg] = kColorStrip;
	colors[ImGuiCol_TextSelectedBg] = WithAlpha( kColorAccentBright, 0.35f );
	colors[ImGuiCol_NavCursor]      = kColorAccentBright;
}

void EditorStyle::PushToolbarStyle( float displayScale )
{
	ImGui::PushStyleColor( ImGuiCol_FrameBg, WithAlpha( kColorStrip, 0.85f ) );
	ImGui::PushStyleColor( ImGuiCol_FrameBgHovered, WithAlpha( kColorStripHovered, 0.9f ) );
	ImGui::PushStyleColor( ImGuiCol_Button, WithAlpha( kColorStrip, 0.85f ) );
	ImGui::PushStyleColor( ImGuiCol_ButtonHovered, WithAlpha( kColorStripHovered, 0.9f ) );
	ImGui::PushStyleVar( ImGuiStyleVar_FramePadding, ImVec2( 8.0f * displayScale, 5.0f * displayScale ) );
	ImGui::PushStyleVar( ImGuiStyleVar_FrameRounding, 4.0f * displayScale );
}

void EditorStyle::PopToolbarStyle()
{
	ImGui::PopStyleVar( 2 );
	ImGui::PopStyleColor( 4 );
}

void EditorStyle::LoadEditorFont( std::string_view commonPath )
{
	const std::filesystem::path fontPath = std::filesystem::path( commonPath ) / "fonts" / "CascadiaMono-Regular.ttf";

	constexpr float kFontSize = 15.0f;

	// Note: ImGui asserts when a font file doesn't exist, so it is checked first
	ImFontAtlas* fonts = ImGui::GetIO().Fonts;
	if( !std::filesystem::is_regular_file( fontPath ) || fonts->AddFontFromFileTTF( fontPath.string().c_str(), kFontSize ) == nullptr )
	{
		GAIA_WARN( "Editor: failed to load the font {}, using ImGui's default one", fontPath.string() );
		fonts->AddFontDefaultVector();
	}
}
