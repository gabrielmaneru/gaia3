#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>

#include <vector>

// Note: The average of the points, or the origin when there are none
Vec3 GetMean( const std::vector<Vec3>& points );

// Note: A symmetric matrix of how the points spread around mean. Its eigenvectors are the directions from most to least spread
Matrix33 GetCovariance( const std::vector<Vec3>& points, const Vec3& mean );
