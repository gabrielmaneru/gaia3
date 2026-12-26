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
	Camera,

	Add,
	Duplicate,
	Rename,
	Delete,
	Save,

	Star
};

constexpr int kEditorIconCount = static_cast<int>( EditorIcon::Star ) + 1;

// The icons of every editor. They are drawn with ImGui on a grid of 24 by 24, so there is no font or image to load, and they are sharp at any
// size
namespace EditorIcons
{
// Note: size is the side of the square around the icon. accent is the color of the part that a selection mode picks
void Draw( ImDrawList* drawList, EditorIcon icon, const Vec2& center, float size, const ImVec4& color, const ImVec4& accent );
void Draw( ImDrawList* drawList, EditorIcon icon, const Vec2& center, float size, const ImVec4& color );

// Note: A square button as tall as a text one, with the accent color while bActive. Returns true when it is pressed
bool Button( const char* id, EditorIcon icon, const char* tooltip, bool bActive = false, bool bEnabled = true );
} // namespace EditorIcons
