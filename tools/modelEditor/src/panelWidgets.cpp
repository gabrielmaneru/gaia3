#include "panelWidgets.h"

#include <imgui.h>

#include <cfloat>

namespace PanelWidgets
{
void ShowTooltip( const std::string& text )
{
	ImGui::SetItemTooltip( "%s", text.c_str() );
}

void ShowWrappedNote( const std::string& text )
{
	ImGui::PushTextWrapPos( 0.0f );
	ImGui::TextDisabled( "%s", text.c_str() );
	ImGui::PopTextWrapPos();
}

bool ToolButton( const char* label, const char* tooltip )
{
	const bool bPressed = ImGui::Button( label, ImVec2( -1.0f, 0.0f ) );
	ShowTooltip( tooltip );
	return bPressed;
}

void BeginList( const char* id )
{
	constexpr float kMaxRows = 9.0f;
	ImGui::SetNextWindowSizeConstraints( ImVec2( 0.0f, 0.0f ), ImVec2( FLT_MAX, ImGui::GetTextLineHeightWithSpacing() * kMaxRows ) );
	ImGui::BeginChild( id, ImVec2( 0.0f, 0.0f ), ImGuiChildFlags_AutoResizeY );
}
} // namespace PanelWidgets
