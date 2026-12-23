#include "app.h"

#include <app/editor/levelEditor.h>
#include <core/platform/input.h>
#include <core/system/log.h>
#include <core/system/time.h>

Window              App::m_Window;
Renderer            App::m_Renderer;
Session             App::m_Session;
unique<EditorShell> App::m_Editor;
u64                 App::m_MaxFrames = 0;

bool App::Init( const AppConfig& config )
{
	m_MaxFrames = config.maxFrames;

	if( !m_Window.Init( config.title, config.canvas ) )
		return false;

	if( !Input::Init( m_Window.GetWindowHandle() ) )
		return false;

	if( !m_Renderer.Init( m_Window.GetProcAddressLoader(), m_Window.GetCanvas() ) )
		return false;

	m_Session.SetPhysicsRate( config.physicsRate );
	if( !m_Session.Init( config.startLevel, config.commonPath, config.appPath, config.extraPaths ) )
		return false;

	if( config.editor.enabled )
	{
		if( config.createEditorFn )
		{
			m_Editor = config.createEditorFn( config.editor );
		}
		else
		{
			m_Editor = new_unique<LevelEditor>( config.editor );
		}

		if( m_Editor == nullptr || !m_Editor->Init( config.commonPath ) )
		{
			GAIA_ERROR( "Editor failed to initialize, continuing without it" );
			m_Editor.reset();
		}
	}

	LinkRenderer();

	GAIA_INFO( "{} initialized", config.title );
	return true;
}

void App::Run()
{
	if( m_Editor == nullptr || m_Editor->StartsPlaying() )
	{
		m_Session.Play();
	}

	Time::Start();
	do
	{
		Time::Update();

		if( !m_Window.IsMinimized() )
		{
			if( m_Editor != nullptr )
			{
				Input::SetCaptured( m_Editor->WantsMouse(), m_Editor->WantsKeyboard() );
			}

			m_Session.Update();

			const rect canvas         = m_Window.GetCanvas();
			const bool bEditorDisplay = m_Editor != nullptr && m_Editor->DisplaysRenderTarget();

			m_Renderer.Render( bEditorDisplay ? m_Editor->GetViewportSize() : canvas );
			if( !bEditorDisplay )
			{
				m_Renderer.PresentToWindow( canvas );
			}

			if( m_Editor != nullptr )
			{
				m_Editor->Draw();
			}

			Input::Update();
		}
		m_Window.Update();
	} while( !m_Window.ShouldClose() && ( m_MaxFrames == 0 || Time::GetFrameCount() < m_MaxFrames ) );
}

void App::Shutdown()
{
	if( m_Editor != nullptr )
	{
		m_Editor->Shutdown();
		m_Editor.reset();
	}

	m_Session.Shutdown();
	m_Renderer.Shutdown();
	m_Window.Shutdown();
}

void App::LinkRenderer()
{
	std::vector<ResourceRefBase*> references;
	m_Renderer.GetReferences( references );
	if( m_Editor != nullptr )
	{
		m_Renderer.Editor_GetReferences( references );
	}

	for( ResourceRefBase* reference : references )
	{
		if( !m_Session.GetResourceManager().Resolve( *reference ) )
		{
			GAIA_ERROR( "Renderer: the {} shader is not available", reference->GetName() );
		}
	}
}
