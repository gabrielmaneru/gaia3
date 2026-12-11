#pragma once

#include <gfx/color.h>
#include <gfx/renderer/rendererTypes.h>
#include <math/vector.h>
#include <system/resource.h>

#include <optional>
#include <string>
#include <string_view>
#include <vector>

class Shader;
class Texture;

struct MaterialData
{
	std::string name;
	Color       diffuseColor = Color::V_White;
	std::string diffuseTexture;

	// Note: map_d, alpha testing is on with one
	std::string opacityTexture;

	// Note: From a map_Bump, bump or norm line
	std::string normalTexture;

	// Note: Negative when the .mtl has no Pr or Pm line, see GetRoughness and GetMetallic
	float       roughness = -1.0f;
	float       metallic  = -1.0f;
	float       shininess = 0.0f;
	std::string roughnessTexture;
	std::string metallicTexture;

	// Note: Unset without a Ke line, see GetEmissiveColor
	std::optional<Color> emissiveColor;
	std::string          emissiveTexture;

	std::string shader = "default";

	// Note: A gaia3 extension, the back side is lit as its own surface
	bool bTwoSided = false;

	// Note: Pr or Pm when given, else 1 with a texture, else roughness from Ns
	float GetRoughness() const;
	float GetMetallic() const;
	Color GetEmissiveColor() const;
};

struct MaterialEntry
{
	MaterialData    data;
	shared<Shader>  shader;
	shared<Texture> diffuseTexture;

	// Note: Its alpha, or its red channel for a gray mask. Null when it can't be found
	shared<Texture> opacityTexture;

	shared<Texture> normalTexture;

	shared<Texture> roughnessTexture;
	shared<Texture> metallicTexture;

	shared<Texture> emissiveTexture;

	bool IsAlphaTested() const { return !data.opacityTexture.empty(); }

	// Note: Split by how often each part changes, so a sorted pass binds a part only when it differs from the last.
	// The model matrix is the drawable's, set as u_Model by whoever draws it

	// Note: What every material drawn with the shader shares in a pass: camera, lights, draw mode and shadow. Makes it
	// the current program
	static void BindShader( const DrawContext& context, const Shader& shader );

	// Note: Its own values, textures and culling, into its shader once BindShader made it current
	void BindMaterial( const DrawContext& context ) const;

	// Note: For passes that only need the shape, like shadow and pick, one shader for every material with the pass's
	// own viewProjection
	static void BindSurfaceShader( const Shader& shader, const Matrix44& viewProjection );
	void        BindSurfaceMaterial( const DrawContext& context, const Shader& shader ) const;

	// Note: Both surface parts and context.model, for a pass drawn unsorted like pick
	void BindSurface( const DrawContext& context, const Matrix44& viewProjection, const Shader& shader ) const;
};

// Note: Named after its .mtl file, so material names in different libraries never clash
class Material : public Resource
{
	RTTI_DECLARE_RESOURCE( Material )
public:
	static constexpr const char* kDefaultName = "default";
	static constexpr const char* kErrorName   = "error";

	explicit Material( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	// Note: Unknown lines are skipped, a file without newmtl lines is one unnamed material
	static bool ReadMtl( std::string_view path, std::vector<MaterialData>& outMaterials );

	// Note: ReadMtl on text already read, source only names it in errors
	static bool ParseMtl( std::string_view text, std::vector<MaterialData>& outMaterials, std::string_view source = "memory" );

	// Note: Each material as a new block, all its values written
	static std::string ToMtl( const std::vector<MaterialData>& materials );

	// Note: Fails without its shader, a missing texture only warns
	static bool MakeEntry( MaterialData data, std::string_view owner, MaterialEntry& outEntry );

	// Note: Keeps the lines a file already has for values it doesn't read or that didn't change
	static bool WriteMtl( std::string_view path, const std::vector<MaterialData>& materials );

	// Note: The error library with a warning when it is missing
	static shared<Material> FindOrError( std::string_view libraryName, std::string_view requester );

	// Note: Kept loaded by the ResourceManager, so callers can keep the pointer
	static const MaterialEntry* FindErrorEntry( std::string_view requester );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	// Note: The first one for an empty name
	const MaterialEntry* FindEntry( std::string_view materialName ) const;

	// Note: Models drawing with it keep their pointers
	bool UpdateEntry( const MaterialData& data );

	bool                              SaveEntries() const;
	const std::vector<MaterialEntry>& GetEntries() const { return m_Entries; }

private:
	std::vector<MaterialEntry> m_Entries;
};
