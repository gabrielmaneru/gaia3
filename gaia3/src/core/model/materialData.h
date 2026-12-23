#pragma once

#include <core/utils/color.h>

#include <optional>
#include <string>

// A material as a .mtl or a model holds it. Its shader and textures are only named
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
