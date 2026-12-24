#include <app/app.h>
#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/geometry/polygon.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/scaledTransform.h>
#include <core/math/vectorTransforms.h>

#include <gtest/gtest.h>

#include <math.h>
#include <vector>

TEST( EditorDebugDrawTests, LinesGoToTheirDepthList )
{
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddLine( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Color::V_Red );
	editorDebugDraw.AddLine( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ), Color( 0.0f, 1.0f, 0.0f, 0.5f ), false );
	editorDebugDraw.AddLine( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ), Color::V_Blue, true );

	ASSERT_EQ( editorDebugDraw.GetLines( true ).size(), 2u );
	ASSERT_EQ( editorDebugDraw.GetLines( false ).size(), 1u );
	EXPECT_TRUE( editorDebugDraw.GetLines( true )[1].to == Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( editorDebugDraw.GetLines( false )[0].color == Color( 0.0f, 1.0f, 0.0f, 0.5f ) );
}

TEST( EditorDebugDrawTests, ClearForgetsEveryLine )
{
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddLine( Vec3::V_Zero, Vec3::V_One, Color::V_White );
	editorDebugDraw.AddLine( Vec3::V_Zero, Vec3::V_One, Color::V_White, false );

	editorDebugDraw.Clear();

	EXPECT_TRUE( editorDebugDraw.GetLines( true ).empty() );
	EXPECT_TRUE( editorDebugDraw.GetLines( false ).empty() );
}

TEST( EditorDebugDrawTests, RenderingNothingNeedsNoContext )
{
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.Render( Matrix44(), nullptr );
	editorDebugDraw.Destroy();
	EXPECT_TRUE( editorDebugDraw.GetLines( true ).empty() );
}

TEST( EditorDebugDrawTests, WithoutItsShaderItForgetsTheShapes )
{
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddLine( Vec3::V_Zero, Vec3::V_One, Color::V_White );
	editorDebugDraw.Render( Matrix44(), nullptr );
	EXPECT_TRUE( editorDebugDraw.GetLines( true ).empty() );
}

TEST( DebugDrawTests, ShapesGoToTheTargetWhileThereIsOne )
{
	EditorDebugDraw target;
	debugDraw::DrawLine( Vec3::V_Zero, Vec3::V_One, Color::V_White );
	debugDraw::SetTarget( &target );
	EXPECT_TRUE( target.GetLines( true ).empty() );

	debugDraw::DrawLine( Vec3::V_Zero, Vec3::V_One, Color::V_White );
	debugDraw::DrawCylinder( Cylinder( Segment( Vec3::V_Zero, Vec3::V_Up ), 0.5f ), Quat::V_Identity, Color::V_White, false );
	debugDraw::SetTarget( nullptr );
	debugDraw::DrawLine( Vec3::V_Zero, Vec3::V_One, Color::V_White );
	EXPECT_EQ( target.GetLines( true ).size(), 1u );
	EXPECT_FALSE( target.GetLines( false ).empty() );
}

TEST( EditorDebugDrawTests, TrianglesGoToTheirDepthList )
{
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddTriangle( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ), Color::V_Red );
	editorDebugDraw.AddTriangle( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 0.0f, 1.0f ), Color::V_Green, false );

	ASSERT_EQ( editorDebugDraw.GetTriangles( true ).size(), 1u );
	ASSERT_EQ( editorDebugDraw.GetTriangles( false ).size(), 1u );
	EXPECT_TRUE( editorDebugDraw.GetTriangles( false )[0].c == Vec3( 0.0f, 0.0f, 1.0f ) );
	EXPECT_TRUE( editorDebugDraw.GetLines( true ).empty() );

	editorDebugDraw.Clear();
	EXPECT_TRUE( editorDebugDraw.GetTriangles( true ).empty() );
	EXPECT_TRUE( editorDebugDraw.GetTriangles( false ).empty() );
}

TEST( EditorDebugDrawTests, AWireBoxIsItsTwelveEdges )
{
	BoundingBox box;
	box.Add( Vec3( -1.0f, -1.0f, -1.0f ) );
	box.Add( Vec3( 1.0f, 1.0f, 1.0f ) );

	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddBox( box, Matrix44(), Color::V_White, false );

	const std::vector<EditorDebugDraw::Line>& lines = editorDebugDraw.GetLines( false );
	ASSERT_EQ( lines.size(), 12u );
	for( const EditorDebugDraw::Line& line : lines )
	{
		EXPECT_FLOAT_EQ( ( line.to - line.from ).LengthSq(), 4.0f );
	}
	EXPECT_TRUE( editorDebugDraw.GetTriangles( false ).empty() );
}

TEST( EditorDebugDrawTests, ASolidBoxIsItsSixFacesAsTriangles )
{
	BoundingBox box;
	box.Add( Vec3( 0.0f, 0.0f, 0.0f ) );
	box.Add( Vec3( 1.0f, 2.0f, 3.0f ) );

	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddBox( box, Matrix44(), Color::V_White, true, true );

	const std::vector<EditorDebugDraw::Triangle>& triangles = editorDebugDraw.GetTriangles( true );
	ASSERT_EQ( triangles.size(), 12u );
	EXPECT_TRUE( editorDebugDraw.GetLines( true ).empty() );

	// Note: 2 * ( 1 * 2 + 2 * 3 + 1 * 3 ) = 22
	float area = 0.0f;
	for( const EditorDebugDraw::Triangle& triangle : triangles )
	{
		area += Cross( triangle.b - triangle.a, triangle.c - triangle.a ).Length() * 0.5f;
	}
	EXPECT_NEAR( area, 22.0f, 0.001f );
}

TEST( EditorDebugDrawTests, BoxesFollowTheirTransform )
{
	BoundingBox box;
	box.Add( Vec3( 0.0f, 0.0f, 0.0f ) );
	box.Add( Vec3( 1.0f, 1.0f, 1.0f ) );

	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddBox( box, GetMatrix44FromScaledTransform( ScaledTransform( Vec3( 10.0f, 0.0f, 0.0f ), Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ) ), Color::V_White );

	BoundingBox drawn;
	for( const EditorDebugDraw::Line& line : editorDebugDraw.GetLines( true ) )
	{
		drawn.Add( line.from );
		drawn.Add( line.to );
	}
	EXPECT_TRUE( drawn.min == Vec3( 10.0f, 0.0f, 0.0f ) );
	EXPECT_TRUE( drawn.max == Vec3( 12.0f, 2.0f, 2.0f ) );
}

TEST( EditorDebugDrawTests, AnEmptyBoxAddsNothing )
{
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddBox( BoundingBox(), Matrix44(), Color::V_White );
	editorDebugDraw.AddBox( BoundingBox(), Matrix44(), Color::V_White, true, true );

	EXPECT_TRUE( editorDebugDraw.GetLines( true ).empty() );
	EXPECT_TRUE( editorDebugDraw.GetTriangles( true ).empty() );
}

TEST( EditorDebugDrawTests, AnAxisAlignedBoxIsTheEdgesBetweenItsCorners )
{
	const AxisAlignedBox box( Vec3( 1.0f, 2.0f, 3.0f ), Vec3( 1.0f, 2.0f, 3.0f ) );
	Vec3                 corners[AxisAlignedBox::kCornerCount];
	box.GetCorners( corners );
	auto isCorner = [&]( const Vec3& point ) {
		for( const Vec3& corner : corners )
		{
			if( IsClose( point, corner, 1e-6f ) )
				return true;
		}
		return false;
	};

	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddAxisAlignedBox( box, Color::V_White );
	const std::vector<EditorDebugDraw::Line>& lines = editorDebugDraw.GetLines( true );
	ASSERT_EQ( lines.size(), 12u );
	for( const EditorDebugDraw::Line& line : lines )
	{
		EXPECT_TRUE( isCorner( line.from ) );
		EXPECT_TRUE( isCorner( line.to ) );
	}

	editorDebugDraw.AddAxisAlignedBox( box, Color::V_White, true, true );
	EXPECT_EQ( editorDebugDraw.GetTriangles( true ).size(), 12u );
}

TEST( EditorDebugDrawTests, AnOrientedBoxIsTheEdgesBetweenItsCorners )
{
	const OrientedBox box( Vec3( 1.0f, 2.0f, 3.0f ), GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ) ), Vec3( 1.0f, 2.0f, 3.0f ) );
	Vec3              corners[OrientedBox::kCornerCount];
	box.GetCorners( corners );
	auto isCorner = [&]( const Vec3& point ) {
		for( const Vec3& corner : corners )
		{
			if( IsClose( point, corner, 1e-5f ) )
				return true;
		}
		return false;
	};

	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddOrientedBox( box, Color::V_White );
	const std::vector<EditorDebugDraw::Line>& lines = editorDebugDraw.GetLines( true );
	ASSERT_EQ( lines.size(), 12u );
	for( const EditorDebugDraw::Line& line : lines )
	{
		EXPECT_TRUE( isCorner( line.from ) );
		EXPECT_TRUE( isCorner( line.to ) );
	}

	editorDebugDraw.AddOrientedBox( box, Color::V_White, true, true );
	EXPECT_EQ( editorDebugDraw.GetTriangles( true ).size(), 12u );
}

TEST( EditorDebugDrawTests, ASphereIsACircleRoundEachAxis )
{
	const Sphere    sphere( Vec3( 1.0f, -2.0f, 3.0f ), 1.5f );
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddSphere( sphere, Color::V_White, false );

	const std::vector<EditorDebugDraw::Line>& lines = editorDebugDraw.GetLines( false );
	EXPECT_EQ( lines.size(), 3u * 32u );
	for( const EditorDebugDraw::Line& line : lines )
	{
		EXPECT_NEAR( line.from.Distance( sphere.center ), sphere.radius, 1e-5f );
		EXPECT_NEAR( line.to.Distance( sphere.center ), sphere.radius, 1e-5f );
	}
}

TEST( EditorDebugDrawTests, ACapsuleIsDrawnOnItsSurface )
{
	const Capsule   capsule( Segment( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 2.0f, 2.0f ) ), 0.5f );
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddCapsule( capsule, Color::V_White );

	// Note: Two circles, four side lines and four half circles
	const std::vector<EditorDebugDraw::Line>& lines = editorDebugDraw.GetLines( true );
	EXPECT_EQ( lines.size(), 2u * 32u + 4u + 4u * 16u );
	for( const EditorDebugDraw::Line& line : lines )
	{
		EXPECT_NEAR( sqrtf( GetDistanceToSegmentSq( line.from, capsule.segment.a, capsule.segment.b ) ), capsule.radius, 1e-5f );
		EXPECT_NEAR( sqrtf( GetDistanceToSegmentSq( line.to, capsule.segment.a, capsule.segment.b ) ), capsule.radius, 1e-5f );
	}

	// Note: With both ends at the same point, it is a sphere
	EditorDebugDraw sphereDraw;
	sphereDraw.AddCapsule( Capsule( Segment( Vec3::V_One, Vec3::V_One ), 0.5f ), Color::V_White );
	EXPECT_EQ( sphereDraw.GetLines( true ).size(), 3u * 32u );
}

TEST( EditorDebugDrawTests, ACylinderIsItsCapsAndFainterSides )
{
	const Cylinder  cylinder( Segment( Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 2.0f, 2.0f ) ), 0.5f );
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddCylinder( cylinder, Quat::V_Identity, Color::V_White );

	const std::vector<EditorDebugDraw::Line>& lines = editorDebugDraw.GetLines( true );
	EXPECT_EQ( lines.size(), 2u * 32u + 4u );
	for( const EditorDebugDraw::Line& line : lines )
	{
		EXPECT_NEAR( sqrtf( Min( line.from.DistanceSq( cylinder.segment.a ), line.from.DistanceSq( cylinder.segment.b ) ) ), cylinder.radius, 1e-5f );
		EXPECT_NEAR( sqrtf( GetDistanceToSegmentSq( line.to, cylinder.segment.a, cylinder.segment.b ) ), cylinder.radius, 1e-5f );
	}
	EXPECT_TRUE( lines.front().color == Color::V_White );
	EXPECT_LT( lines.back().color.a, 1.0f );
}

// Note: Each triangle has to be on the surface and look away from the middle. Their areas add up to a bit less than the round shape's
TEST( EditorDebugDrawTests, ASolidRoundShapeIsTheTrianglesOfItsSurface )
{
	const Segment segment( Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 2.0f, 2.0f, 2.0f ) );
	const float   radius = 0.5f;
	const float   length = segment.a.Distance( segment.b );
	const Quat    turn   = GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) );

	auto checkSurface = [&]( const EditorDebugDraw& draw, const Vec3& a, const Vec3& b, float expectedArea ) {
		EXPECT_TRUE( draw.GetLines( true ).empty() );
		EXPECT_TRUE( draw.GetTriangles( false ).empty() );
		float area = 0.0f;
		for( const EditorDebugDraw::Triangle& triangle : draw.GetTriangles( true ) )
		{
			const Vec3 normal = Cross( triangle.b - triangle.a, triangle.c - triangle.a );
			EXPECT_GT( normal.Length(), 1e-6f );
			EXPECT_GT( normal.Dot( ( triangle.a + triangle.b + triangle.c ) / Scalar( 3.0f ) - ( a + b ) * Scalar( 0.5f ) ), 0.0f );
			area += normal.Length() * 0.5f;
		}
		EXPECT_LT( area, expectedArea );
		EXPECT_GT( area, expectedArea * 0.98f );
	};
	auto checkDistance = [&]( const EditorDebugDraw& draw, const Vec3& a, const Vec3& b ) {
		for( const EditorDebugDraw::Triangle& triangle : draw.GetTriangles( true ) )
		{
			for( const Vec3& point : { triangle.a, triangle.b, triangle.c } )
			{
				EXPECT_NEAR( sqrtf( GetDistanceToSegmentSq( point, a, b ) ), radius, 1e-5f );
			}
		}
	};

	const float     sphereArea = 4.0f * kPi * radius * radius;
	const float     sideArea   = 2.0f * kPi * radius * length;
	EditorDebugDraw sphere;
	sphere.AddSphere( Sphere( segment.a, radius ), turn, Color::V_White, true, true );
	checkSurface( sphere, segment.a, segment.a, sphereArea );
	checkDistance( sphere, segment.a, segment.a );

	EditorDebugDraw capsule;
	capsule.AddCapsule( Capsule( segment, radius ), turn, Color::V_White, true, true );
	checkSurface( capsule, segment.a, segment.b, sphereArea + sideArea );
	checkDistance( capsule, segment.a, segment.b );

	EditorDebugDraw point;
	point.AddCapsule( Capsule( Segment( segment.a, segment.a ), radius ), turn, Color::V_White, true, true );
	EXPECT_EQ( point.GetTriangles( true ).size(), sphere.GetTriangles( true ).size() );

	EditorDebugDraw cylinder;
	cylinder.AddCylinder( Cylinder( segment, radius ), turn, Color::V_White, true, true );
	checkSurface( cylinder, segment.a, segment.b, sideArea + 2.0f * kPi * radius * radius );

	// Note: Nor do they leave an outline for later
	const u64 before = sphere.GetLines( true ).size();
	sphere.AddOutlines( MakePerspective( 1.0f, 1.5f, 0.1f, 100.0f ) );
	EXPECT_EQ( sphere.GetLines( true ).size(), before );
}

TEST( EditorDebugDrawTests, AFrustumIsTheEdgesBetweenItsCorners )
{
	const Frustum   frustum( MakePerspective( 1.0f, 1.5f, 0.5f, 20.0f ) );
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddFrustum( frustum, Color::V_White );

	const std::vector<EditorDebugDraw::Line>& lines = editorDebugDraw.GetLines( true );
	ASSERT_EQ( lines.size(), 12u );
	EXPECT_TRUE( lines[0].from == frustum.corners[0] );
}

TEST( EditorDebugDrawTests, ARayIsALineWithAnArrowhead )
{
	const Ray       ray( Vec3( 1.0f, 1.0f, 1.0f ), Vec3( 0.0f, 0.0f, -1.0f ) );
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddRay( ray, 10.0f, Color::V_White );

	const std::vector<EditorDebugDraw::Line>& lines = editorDebugDraw.GetLines( true );
	ASSERT_EQ( lines.size(), 5u );
	EXPECT_TRUE( lines[0].from == ray.origin );
	EXPECT_TRUE( IsClose( lines[0].to, Vec3( 1.0f, 1.0f, -9.0f ), 1e-6f ) );
	for( size_t i = 1; i < lines.size(); ++i )
	{
		// Note: The lines of the arrowhead go back from the tip and a bit to the side
		EXPECT_TRUE( lines[i].from == lines[0].to );
		EXPECT_NEAR( lines[i].to.z, -8.0f, 1e-5f );
	}
}

TEST( EditorDebugDrawTests, APlaneIsASquareOnItWithItsNormal )
{
	const Plane     plane = Plane::FromPointAndNormal( Vec3( 0.0f, 2.0f, 0.0f ), Vec3( 0.0f, 1.0f, 1.0f ) );
	const Vec3      center( 3.0f, 5.0f, -1.0f );
	EditorDebugDraw editorDebugDraw;
	editorDebugDraw.AddPlane( plane, center, 4.0f, Color::V_White );

	const std::vector<EditorDebugDraw::Line>& lines = editorDebugDraw.GetLines( true );
	ASSERT_GT( lines.size(), 5u );
	for( size_t i = 0; i < 4; ++i )
	{
		EXPECT_NEAR( plane.GetSignedDistance( lines[i].from ), 0.0f, 1e-5f );
		EXPECT_NEAR( lines[i].from.Distance( lines[i].to ), 4.0f, 1e-5f );
	}

	// Note: The dashes go on along the plane, out of the square
	const Vec3 middle = lines[4].from;
	for( size_t i = 5; i < lines.size(); ++i )
	{
		EXPECT_NEAR( plane.GetSignedDistance( lines[i].from ), 0.0f, 1e-5f );
		EXPECT_NEAR( plane.GetSignedDistance( lines[i].to ), 0.0f, 1e-5f );
		EXPECT_GT( lines[i].from.Distance( middle ), lines[0].from.Distance( middle ) );
		EXPECT_GT( lines[i].to.Distance( middle ), lines[i].from.Distance( middle ) );
	}

	// Note: The normal starts at the point of the plane that is nearest to center
	const EditorDebugDraw::Line& normal = lines[4];
	EXPECT_NEAR( plane.GetSignedDistance( normal.from ), 0.0f, 1e-5f );
	EXPECT_TRUE( IsClose( Normalize( center - normal.from ), plane.normal, 1e-5f ) );
	EXPECT_TRUE( IsClose( Normalize( normal.to - normal.from ), plane.normal, 1e-5f ) );
}

TEST( EditorDebugDrawTests, LinesInsideARoundShapeTurnWithIt )
{
	const Sphere  sphere( Vec3( 1.0f, 2.0f, 3.0f ), 0.5f );
	const Capsule capsule( Segment( Vec3::V_Zero, Vec3( 0.0f, 2.0f, 0.0f ) ), 0.5f );
	const Quat    turn = GetQuatFromEuler( Vec3( 0.0f, 45.0f, 0.0f ) );

	EditorDebugDraw still;
	EditorDebugDraw turned;
	still.AddSphere( sphere, Color::V_White );
	still.AddCapsule( capsule, Color::V_White );
	turned.AddSphere( sphere, turn, Color::V_White );
	turned.AddCapsule( capsule, turn, Color::V_White );

	const std::vector<EditorDebugDraw::Line>& stillLines  = still.GetLines( true );
	const std::vector<EditorDebugDraw::Line>& turnedLines = turned.GetLines( true );
	ASSERT_EQ( stillLines.size(), turnedLines.size() );
	for( size_t i = 0; i < stillLines.size(); ++i )
	{
		const Vec3 center = i < 3u * 32u ? sphere.center : Vec3::V_Zero;
		EXPECT_TRUE( IsClose( turnedLines[i].from, center + turn.Rotate( stillLines[i].from - center ), 1e-5f ) ) << i;
		EXPECT_TRUE( IsClose( turnedLines[i].to, center + turn.Rotate( stillLines[i].to - center ), 1e-5f ) ) << i;
	}
}

// Note: At the outline, the line from the eye only touches the surface, so it is at a right angle to the normal there
TEST( EditorDebugDrawTests, OutlinesAreWhereAShapeIsSeenEdgeOn )
{
	const Sphere   sphere( Vec3( 1.0f, -0.5f, 0.0f ), 0.7f );
	const Capsule  capsule( Segment( Vec3( -1.0f, 0.0f, 0.5f ), Vec3( -0.5f, 1.0f, -0.5f ) ), 0.4f );
	const Cylinder cylinder( Segment( Vec3( 0.5f, 0.5f, 1.0f ), Vec3( 1.5f, 0.0f, 0.5f ) ), 0.3f );
	const Matrix44 perspective  = MakePerspective( 1.0f, 1.5f, 0.1f, 100.0f );
	const Matrix44 orthographic = MakeOrthographic( -3.0f, 3.0f, -3.0f, 3.0f, 0.1f, 100.0f );
	for( const Matrix44& projection : { perspective, orthographic } )
	{
		for( const Vec3& euler : { Vec3::V_Zero, Vec3( -30.0f, 50.0f, 0.0f ), Vec3( 60.0f, 200.0f, 10.0f ) } )
		{
			const ScaledTransform camera( GetQuatFromEuler( euler ).Rotate( Vec3( 0.0f, 0.0f, 4.0f ) ), GetQuatFromEuler( euler ), Vec3::V_One );
			const Matrix44        viewProjection = projection * Inverse( GetMatrix44FromScaledTransform( camera ) );
			const Vec3            viewDirection  = GetQuatFromEuler( euler ).Rotate( Vec3( 0.0f, 0.0f, -1.0f ) );
			auto                  checkPoint     = [&]( const Vec3& point, const Vec3& nearest, float radius ) {
				const Vec3 look = IsOrthographic( projection ) ? viewDirection : Normalize( point - camera.position );
				EXPECT_NEAR( point.Distance( nearest ), radius, 1e-3f );
				EXPECT_NEAR( look.Dot( Normalize( point - nearest ) ), 0.0f, 2e-3f );
			};

			EditorDebugDraw sphereDraw;
			sphereDraw.AddSphere( sphere, Color::V_White );
			const u64 sphereInside = sphereDraw.GetLines( true ).size();
			sphereDraw.AddOutlines( viewProjection );
			ASSERT_EQ( sphereDraw.GetLines( true ).size(), sphereInside + 32u );
			for( u64 i = sphereInside; i < sphereDraw.GetLines( true ).size(); ++i )
			{
				checkPoint( sphereDraw.GetLines( true )[i].from, sphere.center, sphere.radius );
			}

			// Note: The outline of a cylinder is only its two side lines, from one cap to the other
			EditorDebugDraw cylinderDraw;
			cylinderDraw.AddCylinder( cylinder, Quat::V_Identity, Color::V_White );
			const u64 cylinderInside = cylinderDraw.GetLines( true ).size();
			cylinderDraw.AddOutlines( viewProjection );
			ASSERT_EQ( cylinderDraw.GetLines( true ).size(), cylinderInside + 2u );
			const Vec3 cylinderAxis = cylinder.segment.b - cylinder.segment.a;
			for( u64 i = cylinderInside; i < cylinderDraw.GetLines( true ).size(); ++i )
			{
				const EditorDebugDraw::Line& line = cylinderDraw.GetLines( true )[i];
				EXPECT_TRUE( IsClose( line.to - line.from, cylinderAxis, 1e-4f ) );
				for( const Vec3& point : { line.from, line.to } )
				{
					const float along = ( point - cylinder.segment.a ).Dot( cylinderAxis ) / cylinderAxis.LengthSq();
					checkPoint( point, cylinder.segment.a + cylinderAxis * Scalar( along ), cylinder.radius );
				}
			}

			EditorDebugDraw capsuleDraw;
			capsuleDraw.AddCapsule( capsule, Color::V_White );
			const u64 capsuleInside = capsuleDraw.GetLines( true ).size();
			capsuleDraw.AddOutlines( viewProjection );
			ASSERT_GT( capsuleDraw.GetLines( true ).size(), capsuleInside + 2u );
			const Vec3 axis = capsule.segment.b - capsule.segment.a;
			for( u64 i = capsuleInside; i < capsuleDraw.GetLines( true ).size(); ++i )
			{
				for( const Vec3& point : { capsuleDraw.GetLines( true )[i].from, capsuleDraw.GetLines( true )[i].to } )
				{
					const float along = Clamp( ( point - capsule.segment.a ).Dot( axis ) / axis.LengthSq(), 0.0f, 1.0f );
					checkPoint( point, capsule.segment.a + axis * Scalar( along ), capsule.radius );
				}
			}
		}
	}
}

// Note: Along its axis, the outline of a capsule is only the circle of its near end
TEST( EditorDebugDrawTests, OutlinesAlsoWorkAlongACapsuleOrCylinderAndInsideASphere )
{
	const Matrix44  projection = MakePerspective( 1.0f, 1.5f, 0.1f, 100.0f );
	EditorDebugDraw along;
	along.AddCapsule( Capsule( Segment( Vec3( 0.0f, 0.0f, -6.0f ), Vec3( 0.0f, 0.0f, -4.0f ) ), 0.5f ), Color::V_White );
	const u64 inside = along.GetLines( true ).size();
	along.AddOutlines( projection );
	ASSERT_EQ( along.GetLines( true ).size(), inside + 32u );
	EXPECT_GT( along.GetLines( true ).back().to.z, -4.0f );

	// Note: Along its axis, a cylinder has no outline, as its caps are always drawn
	EditorDebugDraw alongCylinder;
	alongCylinder.AddCylinder( Cylinder( Segment( Vec3( 0.0f, 0.0f, -6.0f ), Vec3( 0.0f, 0.0f, -4.0f ) ), 0.5f ), Quat::V_Identity, Color::V_White );
	const u64 cylinderLines = alongCylinder.GetLines( true ).size();
	alongCylinder.AddOutlines( projection );
	EXPECT_EQ( alongCylinder.GetLines( true ).size(), cylinderLines );

	EditorDebugDraw around;
	around.AddSphere( Sphere( Vec3( 0.0f, 0.0f, -1.0f ), 2.0f ), Color::V_White );
	around.AddOutlines( projection );
	EXPECT_EQ( around.GetLines( true ).size(), 3u * 32u );

	// Note: Each outline is only drawn once
	around.AddOutlines( projection );
	EXPECT_EQ( around.GetLines( true ).size(), 3u * 32u );
}

TEST( DebugDrawTests, DrawingWithoutAnEditorDoesNothing )
{
	ASSERT_EQ( App::GetEditor(), nullptr );
	debugDraw::DrawLine( Vec3::V_Zero, Vec3::V_One, Color::V_White );
	debugDraw::DrawTriangle( Vec3::V_Zero, Vec3::V_One, Vec3::V_Up, Color::V_White.WithAlpha( 0.25f ), false );
	debugDraw::DrawBox( BoundingBox(), Matrix44(), Color::V_White, true, true );
	debugDraw::DrawAxisAlignedBox( AxisAlignedBox(), Color::V_White );
	debugDraw::DrawOrientedBox( OrientedBox(), Color::V_White );
	debugDraw::DrawSphere( Sphere( Vec3::V_Zero, 1.0f ), Color::V_White );
	debugDraw::DrawCapsule( Capsule( Segment( Vec3::V_Zero, Vec3::V_Up ), 1.0f ), Color::V_White );
	debugDraw::DrawFrustum( Frustum(), Color::V_White );
	debugDraw::DrawRay( Ray(), 1.0f, Color::V_White );
	debugDraw::DrawPlane( Plane(), Vec3::V_Zero, 1.0f, Color::V_White );
}
