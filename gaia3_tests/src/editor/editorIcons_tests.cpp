#include <app/editor/editorIcons.h>

#include <gtest/gtest.h>

TEST( EditorIconsTests, EveryIconDrawsInsideItsSquare )
{
	ImGui::CreateContext();
	ImGuiIO& io    = ImGui::GetIO();
	io.DisplaySize = ImVec2( 400.0f, 400.0f );
	io.IniFilename = nullptr;
	io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
	ImGui::NewFrame();

	const Vec2      center( 200.0f, 200.0f );
	constexpr float kSize = 48.0f;

	// Note: The smooth edges go a bit outside of the shape
	constexpr float kTolerance = 2.0f;

	ImDrawList* drawList = ImGui::GetForegroundDrawList();
	for( int i = 0; i < kEditorIconCount; ++i )
	{
		const int firstVertex = drawList->VtxBuffer.Size;
		EditorIcons::Draw( drawList, static_cast<EditorIcon>( i ), center, kSize, ImVec4( 1.0f, 1.0f, 1.0f, 1.0f ) );

		EXPECT_GT( drawList->VtxBuffer.Size, firstVertex ) << i;
		for( int vertex = firstVertex; vertex < drawList->VtxBuffer.Size; ++vertex )
		{
			const ImVec2 position = drawList->VtxBuffer[vertex].pos;
			EXPECT_NEAR( position.x, center.x, kSize * 0.5f + kTolerance ) << i;
			EXPECT_NEAR( position.y, center.y, kSize * 0.5f + kTolerance ) << i;
		}
	}

	ImGui::EndFrame();
	ImGui::DestroyContext();
}
