#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>

#include <vector>

// Note: The average point, the origin for no points
Vec3 GetMean( const std::vector<Vec3>& points );

// Note: How the points spread around mean, symmetric. Its eigenvectors are the directions of most to least spread
Matrix33 GetCovariance( const std::vector<Vec3>& points, const Vec3& mean );
