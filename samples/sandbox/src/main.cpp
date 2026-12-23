#include <app/app.h>
#include <app/components/cameraComponent.h>
#include <app/components/lightComponent.h>
#include <app/components/modelComponent.h>
#include <components/sunComponent.h>
#include <core/math/quaternionTransforms.h>
#include <core/system/log.h>

#include <charconv>

namespace
{
struct SandboxOptions
{
	bool        bNoEditor = false;
	bool        bNoDock   = false;
	u64         maxFrames = 0;
	std::string level;
};

SandboxOptions ParseArguments( int argc, char** argv )
{
	SandboxOptions options;

	for( int i = 1; i < argc; ++i )
	{
		const std::string_view argument = argv[i];
		if( argument == "-no_editor" )
		{
			options.bNoEditor = true;
		}
		else if( argument == "-no_dock" )
		{
			options.bNoDock = true;
		}
		else if( argument == "-frames" && i + 1 < argc )
		{
			const std::string_view value = argv[++i];

			const auto [parsedEnd, errorCode] = std::from_chars( value.data(), value.data() + value.size(), options.maxFrames );
			if( errorCode != std::errc() || parsedEnd != value.data() + value.size() )
			{
				GAIA_WARN( "Sandbox: invalid frame count {}, running until closed", value );
				options.maxFrames = 0;
			}
		}
		else if( argument == "-level" && i + 1 < argc )
		{
			options.level = argv[++i];
		}
		else
		{
			GAIA_WARN( "Sandbox: unknown argument {}", argument );
		}
	}

	return options;
}

void createDefaultLevel( Level* pLevel )
{
	// Create camera
	Entity* pCamera = pLevel->CreateEntity( "Camera" );
	{
		pCamera->SetPosition( Vec3( 1.0f, 1.0f, -4.12f ) );
		pCamera->SetRotation( MakeLookAtQuat( Vec3::V_Back, Vec3::V_Up ) );
		pCamera->AddComponent<FreeCameraComponent>();
	}

	// Create cube in the middle
	Entity* pCube = pLevel->CreateEntity( "Cube" );
	{
		shared<ModelComponent> pModelComp = pCube->AddComponent<ModelComponent>();
		pModelComp->SetModel( "cube" );
	}

	// Create the sun, following its path through the afternoon sky around the cube
	Entity* pSun = pLevel->CreateEntity( "Sun" );
	{
		shared<DirectionalLightComponent> pSunLight = pSun->AddComponent<DirectionalLightComponent>();
		pSunLight->SetColor( Color( 1.0f, 0.95f, 0.85f ) );
		pSunLight->SetIntensity( 1.0f );
		pSunLight->SetShadowSize( 20.0f );
		pSunLight->SetShadowDepth( 20.0f );

		shared<SunComponent> pSunPath = pSun->AddComponent<SunComponent>();
		pSunPath->SetDistance( 10.0f );
		pSunPath->SetTime( 15.0f );
	}

	// Create a warm point light next to the cube, lighting its left side
	Entity* pLamp = pLevel->CreateEntity( "Point Light" );
	{
		pLamp->SetPosition( Vec3( 1.5f, 0.5f, -1.0f ) );

		shared<PointLightComponent> pLampLight = pLamp->AddComponent<PointLightComponent>();
		pLampLight->SetColor( Color( 1.0f, 0.55f, 0.25f ) );
		pLampLight->SetIntensity( 4.0f );
		pLampLight->SetRange( 5.0f );
	}
}
} // namespace

int main( int argc, char** argv )
{
	const SandboxOptions options = ParseArguments( argc, argv );

	AppConfig config;
	config.canvas     = { 2560, 1440 };
	config.title      = "Sandbox";
	config.startLevel = options.level;
	config.appPath    = PROJECT_ASSETS_PATH;
	config.commonPath = GAIA3_ASSETS_PATH;
	config.extraPaths = { LABS_ASSETS_PATH };

	config.maxFrames = options.maxFrames;

	config.editor.enabled = !options.bNoEditor;
	config.editor.docked  = !options.bNoDock;

	config.editor.gizmoMode = GizmoMode::Translate;

	if( !App::Init( config ) )
		return 1;

	// If New, create a default sandbox level
	{
		Level* pLevel = App::GetSession().GetCurrentLevel();
		GAIA_ASSERT( pLevel != nullptr );
		if( pLevel->IsNew() )
		{
			createDefaultLevel( pLevel );
		}
	}

	App::Run();
	App::Shutdown();
	return 0;
}
