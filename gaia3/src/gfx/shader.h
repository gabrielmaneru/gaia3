#pragma once

#include <gfx/color.h>
#include <math/matrix.h>
#include <system/resource.h>

#include <functional>
#include <string>
#include <string_view>
#include <vector>

// Note: Pasted into .glsl files by an #include line
class ShaderInclude : public Resource
{
	RTTI_DECLARE_RESOURCE( ShaderInclude )
public:
	explicit ShaderInclude( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	const std::string& GetSource() const { return m_Source; }

private:
	std::string m_Source;
};

class Shader : public Resource
{
	RTTI_DECLARE_RESOURCE( Shader )
public:
	using IncludeReaderFn = std::function<bool( std::string_view includeName, std::string& outSource )>;

	explicit Shader( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	// Note: Each stage starts after a "#type vertex" or "#type fragment" line
	static bool SplitStages( std::string_view source, std::string& outVertex, std::string& outFragment );

	// Note: Each include is pasted once, #line lines make errors name the right file, 0 being source
	static bool ResolveIncludes( std::string_view source, const IncludeReaderFn& readIncludeFn, std::string& outSource, std::vector<std::string>& outSourceNames );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	void Use() const;

	// Note: Values for uniforms the shader doesn't declare are ignored
	void SetInt( const char* name, int value ) const;
	void SetUInt( const char* name, u32 value ) const;
	void SetFloat( const char* name, float value ) const;
	void SetVec3( const char* name, const Vec3& value ) const;

	void SetColorRGB( const char* name, const Color& value ) const;
	void SetColorRGBA( const char* name, const Color& value ) const;

	void SetMatrix44( const char* name, const Matrix44& value ) const;

private:
	u32 m_Program = 0;
};
