#pragma once

#include <string>

// Small widgets every panel of the Model Editor draws the same way
namespace PanelWidgets
{
// Note: For the last item drawn
void ShowTooltip( const std::string& text );
void ShowWrappedNote( const std::string& text );

// Note: As wide as the panel. True when pressed
bool ToolButton( const char* label, const char* tooltip );

// Note: Grows with its rows up to a few of them and scrolls from there. Always ended with ImGui::EndChild
void BeginList( const char* id );
} // namespace PanelWidgets
