#pragma once

#include <gfx/color.h>
#include <gfx/rendererTypes.h>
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

	// Note: The map_d texture, a cut-out mask. Having one turns on alpha testing, see MaterialEntry
	std::string opacityTexture;

	// Note: A tangent-space normal map, from a map_Bump, bump or norm line
	std::string normalTexture;

	// Note: The PBR lines most tools write: Pr and Pm set roughness and metallic from 0 to 1, map_Pr and map_Pm give
	// them per pixel from the textures' red channel. Negative means the line is missing, see GetRoughness and
	// GetMetallic. shininess is the classic Ns line, only used for the roughness of materials without PBR lines
	float       roughness = -1.0f;
	float       metallic  = -1.0f;
	float       shininess = 0.0f;
	std::string roughnessTexture;
	std::string metallicTexture;

	// Note: Light the surface gives off whatever lights the scene has, from the Ke colour and the map_Ke texture, like
	// glowing eyes or a screen. Without a Ke line the colour is white when there is a texture, so it shows as painted,
	// and black without one, see GetEmissiveColor
	std::optional<Color> emissiveColor;
	std::string          emissiveTexture;

	std::string shader = "default";

	// Note: From a "two_sided" line, a gaia3 extension. Both sides of each face are drawn, for single-sheet geometry
	// like leaves, and the back side is lit as its own surface
	bool bTwoSided = false;

	// Note: The value the shader multiplies each texture by, like glTF's factors: Pr or Pm when given, otherwise 1 with
	// a texture so it is used as is. Without either, roughness comes from Ns as old exporters write it, and metallic is 0
	float GetRoughness() const;
	float GetMetallic() const;
	Color GetEmissiveColor() const;
};

// Note: One newmtl of a material library, ready to draw with
struct MaterialEntry
{
	MaterialData    data;
	shared<Shader>  shader;
	shared<Texture> diffuseTexture;

	// Note: The map_d texture. Its alpha is the opacity when it has an alpha channel, so map_d can name the colour
	// texture itself, otherwise its red channel is, as for grey masks. Null when the mask can't be found, then the
	// diffuse texture's alpha is used
	shared<Texture> opacityTexture;

	// Note: Null without a normal map, or when it can't be found, then the surface uses the model's normals
	shared<Texture> normalTexture;

	// Note: Null without them, or when they can't be found, then GetRoughness and GetMetallic are used alone
	shared<Texture> roughnessTexture;
	shared<Texture> metallicTexture;

	// Note: Null without one, or when it can't be found, then GetEmissiveColor is used alone
	shared<Texture> emissiveTexture;

	// Note: Pixels whose opacity is under half aren't drawn, only for materials with a map_d line
	bool IsAlphaTested() const { return !data.opacityTexture.empty(); }

	// Note: Selects the shader, then sets the material's values and the object's matrices
	void Bind( const DrawContext& context ) const;

	// Note: Selects a shader of a pass that only needs the surface's shape, like the shadow and pick passes, with what
	// changes which pixels it covers: the matrices, culling and the cut-out. viewProjection is the pass's own, like the
	// sun's for shadows
	void BindSurface( const DrawContext& context, const Matrix44& viewProjection, const Shader& shader ) const;
};

// Note: A .mtl file in materials/, named after the file. Its materials are only seen by the models that use the
// library, so names like "floor" in different libraries never clash
class Material : public Resource
{
	RTTI_DECLARE_RESOURCE( Material )
public:
	static constexpr const char* kDefaultName = "default";
	static constexpr const char* kErrorName   = "error";

	explicit Material( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	// Note: Reads every newmtl of a .mtl file in order: its Kd and Ke colours, its textures, and the "shader" and "two_sided"
	// lines, gaia3 extensions other tools skip like any line they don't know. A file without newmtl lines is one
	// unnamed material
	static bool ReadMtl( std::string_view path, std::vector<MaterialData>& outMaterials );

	// Note: A material ready to draw with, its shader and textures found by name. owner names the library or model in
	// messages. Fails without its shader, a missing texture only warns
	static bool MakeEntry( MaterialData data, std::string_view owner, MaterialEntry& outEntry );

	// Note: Writes the materials as a .mtl file. A file already there keeps its lines this doesn't read, like Ka or illum,
	// and the lines of values that didn't change, texture options included. Changed values replace their lines, new ones
	// are added at the end of their material, and materials the file doesn't have yet are added after the rest
	static bool WriteMtl( std::string_view path, const std::vector<MaterialData>& materials );

	// Note: Returns the named library, or the error library with a warning so a missing one stands out
	static shared<Material> FindOrError( std::string_view libraryName, std::string_view requester );

	// Note: The error library's material, for anything whose material can't be found. The ResourceManager keeps the
	// library loaded until it shuts down, so callers can keep the pointer without holding the library themselves
	static const MaterialEntry* FindErrorEntry( std::string_view requester );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	// Note: The material with that name, or the first one when the name is empty. Null when there is none, entries
	// stay valid while the library is loaded
	const MaterialEntry*              FindEntry( std::string_view materialName ) const;

	// Note: Replaces the values of the material with data's name, its textures and shader found again. Models drawing
	// with it keep pointing at it and draw the new values. False when there is no such material or its shader is missing
	bool UpdateEntry( const MaterialData& data );

	// Note: Writes the library's materials back to its .mtl file, see WriteMtl
	bool SaveEntries() const;
	const std::vector<MaterialEntry>& GetEntries() const { return m_Entries; }

private:
	std::vector<MaterialEntry> m_Entries;
};
