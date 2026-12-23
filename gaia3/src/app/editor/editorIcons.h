#pragma once

#include <core/math/vector.h>

#include <imgui.h>

enum class EditorIcon
{
	Play,
	Pause,
	Stop,
	Step,

	Selection,
	Translate,
	Rotate,
	Scale,

	Vertex,
	Edge,
	Face,
	SubMesh,
	Mesh,

	Shown,
	Hidden,

	Sun,
	PointLight,
	Camera
};

constexpr int kEditorIconCount = static_cast<int>( EditorIcon::Camera ) + 1;

// Every editor's icons, drawn with ImGui's lines and fills on a 24 by 24 grid, so there is no font or image to load and
// they stay sharp at any size
namespace EditorIcons
{
// Note: size is the side of the square it fits in. accent colors what a selection mode picks
void Draw( ImDrawList* drawList, EditorIcon icon, const Vec2& center, float size, const ImVec4& color, const ImVec4& accent );
void Draw( ImDrawList* drawList, EditorIcon icon, const Vec2& center, float size, const ImVec4& color );

// Note: A square as tall as a text button, in the accent color while bActive. True when pressed
bool Button( const char* id, EditorIcon icon, const char* tooltip, bool bActive = false, bool bEnabled = true );
} // namespace EditorIcons
