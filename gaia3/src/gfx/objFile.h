#pragma once

#include <gfx/modelData.h>
#include <gfx/polygonMesh.h>

#include <string_view>

// Note: Reads and writes Wavefront .obj files. Reading gives polygons for editing or ModelData for drawing, Model is the
// resource that owns the drawing result. Writing takes polygons, and what is written reads back the same. Materials
// stay in their .mtl files, the model only names them
class ObjFile
{
public:
	// Note: Keeps the file as it is: positions, UVs and normals as listed, and every face as one polygon. Each object or
	// group (o, g) becomes a mesh, repeated names join the earlier one, and mtllib names are kept in materialLibraries
	static bool Import( std::string_view path, PolygonMesh& outMesh );

	// Note: The polygons built for drawing, see PolygonMesh::BuildModelData: one sub-mesh per material (usemtl) in each
	// mesh, and every face cut into triangles
	static bool Import( std::string_view path, ModelData& outData );

	// Note: The mtllib lines first, then every position, UV and normal in order, then each mesh as an "o" line with
	// its polygons, a usemtl line wherever the material changes. Numbers are written exactly, so nothing drifts over
	// saves. Polygons are written mesh by mesh, and two meshes with the same name would come back as one
	static bool Export( std::string_view path, const PolygonMesh& mesh );
};
