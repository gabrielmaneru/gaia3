#pragma once

#include <string>

// Small widgets that all the panels of the Model Editor share
namespace PanelWidgets
{
// Note: The tooltip of the last item that was drawn
void ShowTooltip( const std::string& text );
void ShowWrappedNote( const std::string& text );

// Note: Is as wide as the panel. Returns true when it is pressed
bool ToolButton( const char* label, const char* tooltip );

// Note: Grows up to a few rows, and then scrolls. Always needs ImGui::EndChild after it
void BeginList( const char* id );
} // namespace PanelWidgets
