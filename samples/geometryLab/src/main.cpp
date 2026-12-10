#include <gaia3.h>

#include "geometryLab.h"

#include <components/cameraComponent.h>
#include <scene/level.h>

#include <charconv>

namespace
{
// Note: 0 runs until the window closes
u64 ParseMaxFrames( int argc, char** argv )
{
	u64 maxFrames = 0;
	for( int i = 1; i < argc; ++i )
	{
		const std::string_view argument = argv[i];
		if( argument == "-frames" && i + 1 < argc )
		{
			const std::string_view value = argv[++i];

			const auto [parsedEnd, errorCode] = std::from_chars( value.data(), value.data() + value.size(), maxFrames );
			if( errorCode != std::errc() || parsedEnd != value.data() + value.size() )
			{
				GAIA_WARN( "Geometry Lab: invalid frame count {}, running until closed", value );
				maxFrames = 0;
			}
		}
		else
		{
			GAIA_WARN( "Geometry Lab: unknown argument {}", argument );
		}
	}
	return maxFrames;
}
} // namespace

int main( int argc, char** argv )
{
	AppConfig config;
	config.canvas     = { 2560, 1440 };
	config.title      = "Geometry Lab";
	config.commonPath = GAIA3_ASSETS_PATH;
	config.maxFrames  = ParseMaxFrames( argc, argv );

	config.editor.enabled   = true;
	config.editor.docked    = false;
	config.editor.gizmoMode = GizmoMode::Translate;
	config.createEditor     = []( const EditorConfig& editorConfig ) -> unique<EditorShell> {
		return new_unique<GeometryLab>( editorConfig );
	};

	if( !App::Init( config ) )
		return 1;

	Entity* camera = App::GetSession().GetCurrentLevel()->CreateEntity( "Camera" );
	camera->AddComponent<OrbitCameraComponent>()->SetOrbit( Vec3::V_Zero, 12.0f, 25.0f, -25.0f );

	App::Run();
	App::Shutdown();
	return 0;
}
