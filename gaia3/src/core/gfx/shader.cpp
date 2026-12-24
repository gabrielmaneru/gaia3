#include "shader.h"

#include <core/system/log.h>
#include <core/utils/containers.h>

#include <glad/glad.h>

#include <fstream>
#include <sstream>

RTTI_DEFINE_RESOURCE( Shader,
                      RTTI_RESOURCE_FOLDER( "shaders" ),
                      RTTI_RESOURCE_EXTENSIONS( ".glsl" ) )

RTTI_DEFINE_RESOURCE( ShaderInclude,
                      RTTI_RESOURCE_FOLDER( "shaders" ),
                      RTTI_RESOURCE_EXTENSIONS( ".glsli" ) )

namespace
{
bool ReadTextFile( std::string_view path, std::string& outText )
{
	std::ifstream file{ std::string( path ) };
	if( !file.is_open() )
		return false;

	std::stringstream text;
	text << file.rdbuf();
	outText = text.str();
	return true;
}

// Note: Empty when the line isn't an #include
std::string ReadIncludeName( const std::string& line )
{
	std::istringstream lineStream( line );
	std::string        keyword;
	lineStream >> keyword;
	if( keyword != "#include" )
		return {};

	const u64 open  = line.find( '"' );
	const u64 close = open != std::string::npos ? line.find( '"', open + 1 ) : std::string::npos;
	if( close == std::string::npos )
		return {};

	return line.substr( open + 1, close - open - 1 );
}

std::vector<ResourceRef<ShaderInclude>> FindIncludes( const std::string& source )
{
	std::vector<ResourceRef<ShaderInclude>> includes;
	std::istringstream                      stream( source );
	std::string                             line;
	while( std::getline( stream, line ) )
	{
		const std::string name = ReadIncludeName( line );
		if( !name.empty() )
		{
			includes.emplace_back( name );
		}
	}
	return includes;
}

void AddIncludes( std::vector<ResourceRef<ShaderInclude>>& includes, std::vector<ResourceRefBase*>& outReferences )
{
	for( ResourceRef<ShaderInclude>& include : includes )
	{
		outReferences.push_back( &include );
	}
}

bool PasteIncludes( std::string_view source, int sourceIndex, const Shader::IncludeReaderFn& readIncludeFn, std::string& outSource, std::vector<std::string>& outSourceNames )
{
	std::istringstream stream{ std::string( source ) };
	std::string        line;
	int                lineNumber = 0;
	while( std::getline( stream, line ) )
	{
		++lineNumber;

		std::istringstream lineStream( line );
		std::string        keyword;
		lineStream >> keyword;
		if( keyword != "#include" )
		{
			outSource.append( line );
			outSource.push_back( '\n' );
			continue;
		}

		const std::string includeName = ReadIncludeName( line );
		if( includeName.empty() )
		{
			GAIA_ERROR( "Shader: {} line {}: an include needs its name in quotes, like #include \"pbr.glsli\"", outSourceNames[sourceIndex], lineNumber );
			return false;
		}

		// Note: It was already added, so an empty line keeps the line count
		if( Contains( outSourceNames, includeName ) )
		{
			outSource.push_back( '\n' );
			continue;
		}

		std::string includeSource;
		if( !readIncludeFn( includeName, includeSource ) )
		{
			GAIA_ERROR( "Shader: {} line {}: include {} is not available", outSourceNames[sourceIndex], lineNumber, includeName );
			return false;
		}

		outSourceNames.push_back( includeName );
		const int includeIndex = static_cast<int>( outSourceNames.size() ) - 1;

		outSource.append( "#line 1 " + std::to_string( includeIndex ) + "\n" );
		if( !PasteIncludes( includeSource, includeIndex, readIncludeFn, outSource, outSourceNames ) )
			return false;

		outSource.append( "#line " + std::to_string( lineNumber + 1 ) + " " + std::to_string( sourceIndex ) + "\n" );
	}

	return true;
}

// Note: The driver names files by index in its messages, like "1(12)"
std::string ListSourceNames( const std::vector<std::string>& sourceNames )
{
	std::string list;
	for( u64 i = 0; i < sourceNames.size(); ++i )
	{
		list += ( i == 0 ? "" : ", " ) + std::to_string( i ) + " is " + sourceNames[i];
	}
	return list;
}

u32 CompileStage( u32 type, const std::string& source, std::string_view shaderName, const std::vector<std::string>& sourceNames )
{
	const char* sourceText = source.c_str();

	const u32 stage = glCreateShader( type );
	glShaderSource( stage, 1, &sourceText, nullptr );
	glCompileShader( stage );

	int compileResult = 0;
	glGetShaderiv( stage, GL_COMPILE_STATUS, &compileResult );
	if( compileResult == GL_FALSE )
	{
		char logBuffer[512] = {};
		glGetShaderInfoLog( stage, sizeof( logBuffer ), nullptr, logBuffer );
		GAIA_ERROR( "Shader {}: {} stage failed to compile ({}): {}", shaderName, type == GL_VERTEX_SHADER ? "vertex" : "fragment", ListSourceNames( sourceNames ), logBuffer );
		glDeleteShader( stage );
		return 0;
	}

	return stage;
}
} // namespace

ShaderInclude::ShaderInclude( std::string_view path, ResourceState state )
    : Resource( path, state )
{
}

bool ShaderInclude::LoadInternal()
{
	if( !ReadTextFile( GetPath(), m_Source ) )
	{
		GAIA_ERROR( "ShaderInclude {}: failed to open {}", GetName(), GetPath() );
		return false;
	}

	m_Includes = FindIncludes( m_Source );
	return true;
}

bool ShaderInclude::UnloadInternal()
{
	m_Source.clear();
	m_Includes.clear();
	return true;
}

void ShaderInclude::GetReferences( std::vector<ResourceRefBase*>& outReferences )
{
	AddIncludes( m_Includes, outReferences );
}

Shader::Shader( std::string_view path, ResourceState state )
    : Resource( path, state )
{
}

bool Shader::ResolveIncludes( std::string_view source, const IncludeReaderFn& readIncludeFn, std::string& outSource, std::vector<std::string>& outSourceNames )
{
	outSource.clear();
	outSourceNames.clear();
	outSourceNames.emplace_back( "main" );

	return PasteIncludes( source, 0, readIncludeFn, outSource, outSourceNames );
}

bool Shader::SplitStages( std::string_view source, std::string& outVertex, std::string& outFragment )
{
	outVertex.clear();
	outFragment.clear();

	// Note: Lines before the first #type line aren't in any stage
	std::string* currentStage = nullptr;

	std::istringstream stream{ std::string( source ) };
	std::string        line;
	while( std::getline( stream, line ) )
	{
		std::istringstream lineStream( line );
		std::string        keyword;
		lineStream >> keyword;

		if( keyword == "#type" )
		{
			std::string stageName;
			lineStream >> stageName;

			if( stageName == "vertex" )
			{
				currentStage = &outVertex;
			}
			else if( stageName == "fragment" )
			{
				currentStage = &outFragment;
			}
			else
			{
				GAIA_ERROR( "Shader: unknown stage {}", stageName );
				return false;
			}
			continue;
		}

		if( currentStage != nullptr )
		{
			currentStage->append( line );
			currentStage->push_back( '\n' );
		}
	}

	return !outVertex.empty() && !outFragment.empty();
}

bool Shader::LoadInternal()
{
	std::string fileText;
	if( !ReadTextFile( GetPath(), fileText ) )
	{
		GAIA_ERROR( "Shader {}: failed to open {}", GetName(), GetPath() );
		return false;
	}

	if( !SplitStages( fileText, m_VertexSource, m_FragmentSource ) )
	{
		GAIA_ERROR( "Shader {}: needs a \"#type vertex\" and a \"#type fragment\" section", GetName() );
		return false;
	}

	m_Includes = FindIncludes( m_VertexSource + m_FragmentSource );
	return true;
}

void Shader::GetReferences( std::vector<ResourceRefBase*>& outReferences )
{
	AddIncludes( m_Includes, outReferences );
}

bool Shader::LinkInternal()
{
	// Note: The includes inside another one are added once that one is read
	std::vector<ResourceRef<ShaderInclude>> includes      = m_Includes;
	auto                                    readIncludeFn = [&includes]( std::string_view includeName, std::string& outSource ) {
		shared<ShaderInclude> found;
		for( const ResourceRef<ShaderInclude>& include : includes )
		{
			if( include.GetName() == includeName && include.Get() != nullptr )
			{
				found = include.Get();
				break;
			}
		}
		if( found == nullptr )
			return false;

		includes.insert( includes.end(), found->GetIncludes().begin(), found->GetIncludes().end() );
		outSource = found->GetSource();
		return true;
	};

	std::string              vertexWithIncludes;
	std::string              fragmentWithIncludes;
	std::vector<std::string> vertexSourceNames;
	std::vector<std::string> fragmentSourceNames;
	if( !ResolveIncludes( m_VertexSource, readIncludeFn, vertexWithIncludes, vertexSourceNames ) || !ResolveIncludes( m_FragmentSource, readIncludeFn, fragmentWithIncludes, fragmentSourceNames ) )
	{
		GAIA_ERROR( "Shader {}: an include could not be pasted", GetName() );
		return false;
	}
	vertexSourceNames[0]   = GetName();
	fragmentSourceNames[0] = GetName();

	const u32 vertexStage   = CompileStage( GL_VERTEX_SHADER, vertexWithIncludes, GetName(), vertexSourceNames );
	const u32 fragmentStage = CompileStage( GL_FRAGMENT_SHADER, fragmentWithIncludes, GetName(), fragmentSourceNames );
	if( vertexStage == 0 || fragmentStage == 0 )
	{
		glDeleteShader( vertexStage );
		glDeleteShader( fragmentStage );
		return false;
	}

	m_Program = glCreateProgram();
	glAttachShader( m_Program, vertexStage );
	glAttachShader( m_Program, fragmentStage );
	glLinkProgram( m_Program );

	// Note: The linked program keeps what it needs from the stages
	glDeleteShader( vertexStage );
	glDeleteShader( fragmentStage );

	int linkResult = 0;
	glGetProgramiv( m_Program, GL_LINK_STATUS, &linkResult );
	if( linkResult == GL_FALSE )
	{
		char logBuffer[512] = {};
		glGetProgramInfoLog( m_Program, sizeof( logBuffer ), nullptr, logBuffer );
		GAIA_ERROR( "Shader {}: failed to link: {}", GetName(), logBuffer );
		glDeleteProgram( m_Program );
		m_Program = 0;
		return false;
	}

	m_VertexSource.clear();
	m_FragmentSource.clear();
	return true;
}

bool Shader::UnloadInternal()
{
	// Note: A shader that couldn't be linked has no program
	if( m_Program != 0 )
	{
		glDeleteProgram( m_Program );
	}
	m_Program = 0;
	m_Includes.clear();
	m_VertexSource.clear();
	m_FragmentSource.clear();
	return true;
}

void Shader::Use() const
{
	glUseProgram( m_Program );
}

void Shader::SetInt( const char* name, int value ) const
{
	glUniform1i( glGetUniformLocation( m_Program, name ), value );
}

void Shader::SetUInt( const char* name, u32 value ) const
{
	glUniform1ui( glGetUniformLocation( m_Program, name ), value );
}

void Shader::SetFloat( const char* name, float value ) const
{
	glUniform1f( glGetUniformLocation( m_Program, name ), value );
}

void Shader::SetVec3( const char* name, const Vec3& value ) const
{
	glUniform3f( glGetUniformLocation( m_Program, name ), value.x, value.y, value.z );
}

void Shader::SetColorRGB( const char* name, const Color& value ) const
{
	glUniform3f( glGetUniformLocation( m_Program, name ), value.r, value.g, value.b );
}

void Shader::SetColorRGBA( const char* name, const Color& value ) const
{
	glUniform4f( glGetUniformLocation( m_Program, name ), value.r, value.g, value.b, value.a );
}

void Shader::SetMatrix44( const char* name, const Matrix44& value ) const
{
	glUniformMatrix4fv( glGetUniformLocation( m_Program, name ), 1, GL_FALSE, &value.m00 );
}
