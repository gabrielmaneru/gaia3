#include "boundingVolumeScene.h"

#include "labMath.h"

#include <app/editor/editorIcons.h>
#include <core/editor/debugDraw.h>
#include <core/math/boundingBox.h>
#include <core/math/conversions.h>
#include <core/math/geometry/boundingVolume.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/rigidTransform.h>
#include <core/math/vectorTransforms.h>
#include <core/utils/color.h>

#include <imgui.h>

#include <math.h>
#include <random>

BoundingVolumeScene::BoundingVolumeScene()
{
	AddSetup( GetName(), "What each method finds around the same points. A star marks the smallest." ).view.distance = 8.0f;
	SetHelp( "The world's axes matter to the box center and Ritter's spheres and to the axis aligned box, not to the others. The "
	         "iterative sphere is usually the tightest, and the box center's the loosest. The points of a model are its vertices, "
	         "from thousands for the teapot to a hundred thousand for the dragon." );

	m_Handle = AddHandle( "Cloud", Vec3::V_Zero );
	MakeCloud();
}

const char* BoundingVolumeScene::GetCloudName( Cloud cloud )
{
	switch( cloud )
	{
	case Cloud::Cube:
		return "Cube";
	case Cloud::ThinCloud:
		return "Thin cloud";
	case Cloud::SphereSurface:
		return "Sphere surface";
	case Cloud::Blob:
		return "Blob";
	case Cloud::Teapot:
	case Cloud::Suzanne:
	case Cloud::Bunny:
	case Cloud::Dragon:
		return GetLabModelName( GetCloudModel( cloud ) );
	case Cloud::Count:
		break;
	}
	return "";
}

LabModel BoundingVolumeScene::GetCloudModel( Cloud cloud )
{
	// Note: The models of Cloud come after its cylinder, in the same order as in LabModel
	return static_cast<LabModel>( static_cast<u32>( LabModel::Teapot ) + static_cast<u32>( cloud ) - static_cast<u32>( Cloud::Teapot ) );
}

const char* BoundingVolumeScene::GetVolumeName( Volume volume )
{
	switch( volume )
	{
	case Volume::BoxCenterSphere:
		return "Box center sphere";
	case Volume::RitterSphere:
		return "Ritter's sphere";
	case Volume::PrincipalAxisSphere:
		return "Principal axis sphere";
	case Volume::IterativeSphere:
		return "Iterative sphere";
	case Volume::AxisAlignedBox:
		return "Axis aligned box";
	case Volume::OrientedBox:
		return "Oriented box";
	case Volume::Count:
		break;
	}
	return "";
}

const Color& BoundingVolumeScene::GetVolumeColor( Volume volume )
{
	switch( volume )
	{
	case Volume::BoxCenterSphere:
		return Color::V_Orange;
	case Volume::RitterSphere:
		return Color::V_Cyan;
	case Volume::PrincipalAxisSphere:
		return Color::V_Magenta;
	case Volume::IterativeSphere:
		return Color::V_Green;
	case Volume::AxisAlignedBox:
		return Color::V_LightBlue;
	case Volume::OrientedBox:
	case Volume::Count:
		break;
	}
	return Color::V_Pink;
}

void BoundingVolumeScene::MakeCloud()
{
	std::mt19937                          random( m_Seed );
	std::uniform_real_distribution<float> spread( -1.0f, 1.0f );
	std::normal_distribution<float>       bell( 0.0f, 1.0f );

	m_bMeasured = false;
	m_Points    = IsModel( m_Cloud ) ? GetLabModel( GetCloudModel( m_Cloud ) ).positions : std::vector<Vec3>();
	UpdatePath();
	if( IsModel( m_Cloud ) )
		return;

	for( int i = 0; i < m_Count; ++i )
	{
		switch( m_Cloud )
		{
		case Cloud::Cube:
			m_Points.push_back( Vec3( spread( random ), spread( random ), spread( random ) ) );
			break;
		case Cloud::ThinCloud:
			m_Points.push_back( Vec3( spread( random ) * 2.0f, spread( random ) * 0.15f, spread( random ) * 0.15f ) );
			break;
		case Cloud::SphereSurface:
			m_Points.push_back( NormalizeSafe( Vec3( bell( random ), bell( random ), bell( random ) ), Vec3::V_Up ) );
			break;
		default:
			m_Points.push_back( Vec3( bell( random ) * 0.8f, bell( random ) * 0.5f, bell( random ) * 0.3f ) );
			break;
		}
	}
}

void BoundingVolumeScene::UpdatePath()
{
	// Note: Every volume is measured again while the points turn, which takes too long for the largest models
	constexpr u64 kMostPoints = 10000;

	if( m_Points.size() > kMostPoints )
	{
		SetPath( m_Handle, LabPathFn() );
		return;
	}
	SetPath( m_Handle, []( float time ) {
		const Vec3 euler( 20.0f * sinf( time * 0.3f ), time * 12.0f, 25.0f * sinf( time * 0.4f ) );
		return ScaledTransform( RigidTransform( Vec3::V_Zero, GetQuatFromEuler( euler ) ), Vec3::V_One );
	} );
}

void BoundingVolumeScene::Measure( const Matrix44& matrix )
{
	if( m_bMeasured && IsClose( matrix, m_Measured, 0.0f ) )
		return;

	m_bMeasured = true;
	m_Measured  = matrix;
	m_MovedPoints.clear();
	m_MovedPoints.reserve( m_Points.size() );
	for( const Vec3& point : m_Points )
	{
		m_MovedPoints.push_back( TransformPoint( matrix, point ) );
	}

	// Note: In the order of Volume, where the spheres go before the boxes
	m_Spheres[0] = GetSphereBoxCenter( m_MovedPoints );
	m_Spheres[1] = GetSphereRitter( m_MovedPoints );
	m_Spheres[2] = GetSpherePrincipalAxis( m_MovedPoints );
	m_Spheres[3] = GetSphereIterative( m_MovedPoints );
	for( u32 i = 0; i < 4; ++i )
	{
		m_Sizes[i] = m_Spheres[i].radius;
	}

	BoundingBox bounds;
	for( const Vec3& point : m_MovedPoints )
	{
		bounds.Add( point );
	}
	m_Box                                               = AxisAlignedBox( bounds );
	m_OrientedBox                                       = GetBoxPrincipalAxis( m_MovedPoints );
	m_Sizes[static_cast<u32>( Volume::AxisAlignedBox )] = 8.0f * m_Box.halfSize.x * m_Box.halfSize.y * m_Box.halfSize.z;
	m_Sizes[static_cast<u32>( Volume::OrientedBox )]    = 8.0f * m_OrientedBox.halfSize.x * m_OrientedBox.halfSize.y * m_OrientedBox.halfSize.z;
}

void BoundingVolumeScene::Update()
{
	Measure( GetHandleMatrix( m_Handle ) );

	if( IsModel( m_Cloud ) )
	{
		m_ModelView.Show( GetCloudModel( m_Cloud ), GetHandleMatrix( m_Handle ) );
	}
	else
	{
		m_ModelView.Hide();
		for( const Vec3& point : m_MovedPoints )
		{
			debugDraw::DrawLine( point - Vec3( 0.02f, 0.0f, 0.0f ), point + Vec3( 0.02f, 0.0f, 0.0f ), Color::V_White );
			debugDraw::DrawLine( point - Vec3( 0.0f, 0.02f, 0.0f ), point + Vec3( 0.0f, 0.02f, 0.0f ), Color::V_White );
		}
	}

	for( u32 i = 0; i < 4; ++i )
	{
		if( m_bShown[i] )
		{
			debugDraw::DrawSphere( m_Spheres[i], GetVolumeColor( static_cast<Volume>( i ) ) );
		}
	}
	if( m_bShown[static_cast<u32>( Volume::AxisAlignedBox )] )
	{
		debugDraw::DrawAxisAlignedBox( m_Box, GetVolumeColor( Volume::AxisAlignedBox ) );
	}
	if( m_bShown[static_cast<u32>( Volume::OrientedBox )] )
	{
		debugDraw::DrawOrientedBox( m_OrientedBox, GetVolumeColor( Volume::OrientedBox ) );
	}
}

void BoundingVolumeScene::DrawWindow()
{
	bool bChanged = false;
	if( ImGui::BeginCombo( "Points", GetCloudName( m_Cloud ) ) )
	{
		for( u32 i = 0; i < static_cast<u32>( Cloud::Count ); ++i )
		{
			const Cloud cloud = static_cast<Cloud>( i );
			if( ImGui::Selectable( GetCloudName( cloud ), cloud == m_Cloud ) )
			{
				m_Cloud  = cloud;
				bChanged = true;
			}
		}
		ImGui::EndCombo();
	}
	if( IsModel( m_Cloud ) )
	{
		ImGui::Text( "%llu vertices", static_cast<unsigned long long>( m_Points.size() ) );
	}
	else
	{
		bChanged = ImGui::SliderInt( "Count", &m_Count, 2, 1000 ) || bChanged;
		if( ImGui::Button( "New points" ) )
		{
			++m_Seed;
			bChanged = true;
		}
	}
	if( bChanged )
	{
		MakeCloud();
	}

	// Note: The radius of the spheres and then the volume of the boxes, with a star after the smallest of each
	const u32                firstBox = static_cast<u32>( Volume::AxisAlignedBox );
	const std::vector<float> radii( m_Sizes, m_Sizes + firstBox );
	const std::vector<float> volumes( m_Sizes + firstBox, m_Sizes + static_cast<u32>( Volume::Count ) );
	for( u32 i = 0; i < static_cast<u32>( Volume::Count ); ++i )
	{
		const Volume volume = static_cast<Volume>( i );
		const Color& color  = GetVolumeColor( volume );
		if( i == 0 || i == firstBox )
		{
			ImGui::SeparatorText( i == 0 ? "Radius" : "Volume" );
		}
		ImGui::PushID( static_cast<int>( i ) );
		ImGui::Checkbox( "##Shown", &m_bShown[i] );
		ImGui::SameLine();
		ImGui::TextColored( ImVec4( color.r, color.g, color.b, 1.0f ), "%-22s %.3f", GetVolumeName( volume ), m_Sizes[i] );
		if( i < firstBox ? IsSmallestShown( radii, i ) : IsSmallestShown( volumes, i - firstBox ) )
		{
			const float size = ImGui::GetTextLineHeight();
			ImGui::SameLine();
			ImGui::Dummy( ImVec2( size, size ) );
			const ImVec2 from = ImGui::GetItemRectMin();
			const Vec2   center( from.x + size * 0.5f, from.y + size * 0.5f );
			EditorIcons::Draw( ImGui::GetWindowDrawList(), EditorIcon::Star, center, size, ImVec4( Color::V_Gold.r, Color::V_Gold.g, Color::V_Gold.b, 1.0f ) );
			ImGui::SetItemTooltip( "The smallest one" );
		}
		ImGui::PopID();
	}
}
