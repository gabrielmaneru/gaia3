#pragma once

#include <core/types.h>
#include <math/shapes/convexHull.h>
#include <math/vector.h>
#include <system/resource.h>

#include <string>
#include <string_view>
#include <vector>

// A flat end of a collider, across one of its axes
struct ColliderCut
{
	static constexpr u32 kSideCount = 6;

	// Note: +X, -X, +Y, -Y, +Z, -Z
	u32 side = 3;

	// Note: How deep it goes from that side, as a share of the way to the other one
	float depth = 0.0f;
};

// What the Model Editor makes a piece with, kept to go on from there
struct ColliderSettings
{
	u32 maxCorners = 32;

	// Note: 0 is inside the model and 1 around all of it
	float fit = 0.5f;

	// Note: Corners that stay when it is made again
	std::vector<Vec3>        pinned;
	std::vector<ColliderCut> cuts;

	// Note: By name, empty for the whole model
	std::vector<std::string> meshes;
};

struct ColliderPiece
{
	ColliderSettings settings;
	ConvexHull       hull;
};

// The convex pieces of a collider made for physics, from a .collider
class ColliderAsset : public Resource
{
	RTTI_DECLARE_RESOURCE( ColliderAsset )
public:
	explicit ColliderAsset( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	// Note: False when a piece isn't a closed convex solid
	static bool ReadFile( std::string_view path, std::vector<ColliderPiece>& outPieces );
	static bool WriteFile( std::string_view path, const std::vector<ColliderPiece>& pieces );

	// Note: What is in the file
	static bool        ReadText( const std::string& text, std::vector<ColliderPiece>& outPieces );
	static std::string WriteText( const std::vector<ColliderPiece>& pieces );

	bool LoadInternal() override;
	bool UnloadInternal() override;
	bool SaveAsInternal( std::string_view path ) override;

	const std::vector<ColliderPiece>& GetPieces() const { return m_Pieces; }
	std::vector<ConvexHull>           GetHulls() const;

private:
	std::vector<ColliderPiece> m_Pieces;
};
