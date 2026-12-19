#include "labRagdoll.h"

#include "labModels.h"

#include <gfx/model/utils/fbxFile.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/colliderAsset.h>
#include <physics/physicsWorld.h>

#include <utility>

namespace
{
const ColliderData& GetHumanoidCollider()
{
	static ColliderData data;
	if( data.IsEmpty() )
	{
		ColliderAsset::ReadFile( LABS_ASSETS_PATH "colliders/humanoid.collider", data );
	}
	return data;
}

const ModelData& GetHumanoidModel()
{
	static ModelData model;
	if( model.positions.empty() )
	{
		FbxFile::Import( LABS_ASSETS_PATH "models/humanoid.fbx", model );
	}
	return model;
}
} // namespace

LabRagdoll::LabRagdoll( PhysicsWorld& world, const RigidTransform& place )
    : m_World( world )
{
	constexpr float kMass = 74.0f;

	const ColliderData& data   = GetHumanoidCollider();
	float               weight = 0.0f;
	for( const ColliderBody& body : data.bodies )
	{
		Part& part = *m_Parts.emplace_back( new_unique<Part>() );
		for( const ColliderShape& shape : body.shapes )
		{
			RigidTransform   pose;
			unique<Collider> collider = MakeCollider( shape, Vec3::V_One, pose );
			part.collider.AddShape( std::move( collider ), pose, shape.density );
		}
		weight += part.collider.GetMassProperties().volume;
	}

	// Note: Each body weighs its share, by its volume and density
	for( const unique<Part>& part : m_Parts )
	{
		const MassProperties properties = part->collider.GetMassProperties();
		part->collider.SetBody( &part->body );
		part->body.SetMassProperties( kMass * properties.volume / weight, properties );
		part->body.Place( place );
		m_World.AddBody( &part->body );
		m_World.AddCollider( &part->collider );
	}
	for( const ColliderJoint& joint : data.joints )
	{
		m_Joints.push_back( MakeJoint( joint, &m_Parts[joint.first]->body, &m_Parts[joint.second]->body, place ) );
		m_World.AddJoint( m_Joints.back().get() );
	}
}

LabRagdoll::~LabRagdoll()
{
	// Note: The joints go with the bodies
	for( const unique<Part>& part : m_Parts )
	{
		m_World.RemoveCollider( &part->collider );
		m_World.RemoveBody( &part->body );
	}
}

void LabRagdoll::SetFriction( float torque )
{
	for( const unique<Joint>& joint : m_Joints )
	{
		joint->SetFriction( torque );
	}
}

void LabRagdoll::SetVelocity( const Vec3& linear, const Vec3& angular )
{
	for( const unique<Part>& part : m_Parts )
	{
		const Vec3 fromPelvis = part->body.GetCentroid() - m_Parts.front()->body.GetCentroid();
		part->body.SetLinearVelocity( linear + Cross( angular, fromPelvis ) );
		part->body.SetAngularVelocity( angular );
	}
}

float LabRagdoll::GetFastest() const
{
	float speed = 0.0f;
	for( const unique<Part>& part : m_Parts )
	{
		speed = Max( speed, part->body.GetLinearVelocity().Length() );
	}
	return speed;
}

void LabRagdoll::DrawModel( const Color& color ) const
{
	const ModelData& model = GetHumanoidModel();
	if( m_Parts.empty() || model.boneIndices.size() != model.positions.size() )
		return;

	// Note: A bone without a body stays with the main one
	std::vector<const RigidBody*> boneBodies( model.skeletonData.GetBoneCount(), &m_Parts.front()->body );
	for( u64 i = 0; i < m_Parts.size(); ++i )
	{
		const u32 bone = GetHumanoidCollider().bodies[i].bone;
		if( bone < boneBodies.size() )
		{
			boneBodies[bone] = &m_Parts[i]->body;
		}
	}

	// Note: Each part of it follows only one bone, so the first of a vertex is enough
	std::vector<Vec3> points;
	for( u64 i = 0; i < model.positions.size(); ++i )
	{
		const u32 bone = model.palette.entries[model.boneIndices[i][0]].bone;
		points.push_back( TransformPoint( boneBodies[bone]->GetInterpolatedPose(), model.positions[i] ) );
	}
	DrawLabModel( model, points, color );
}
