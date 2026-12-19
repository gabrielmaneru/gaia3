#pragma once

#include <gfx/color.h>
#include <math/rigidTransform.h>
#include <physics/collider/compoundCollider.h>
#include <physics/joints/joint.h>
#include <physics/rigidBody.h>

#include <vector>

class PhysicsWorld;

// The humanoid of the labs' shared assets, with the bodies and joints of its .collider. It is in a PhysicsWorld for as long as it
// exists, and empty when its files are missing
class LabRagdoll
{
public:
	// Note: Standing, with place between its feet and looking to its front
	LabRagdoll( PhysicsWorld& world, const RigidTransform& place );
	~LabRagdoll();

	LabRagdoll( const LabRagdoll& )            = delete;
	LabRagdoll& operator=( const LabRagdoll& ) = delete;

	const std::vector<unique<Joint>>& GetJoints() const { return m_Joints; }

	// Note: Of every joint, see Joint::SetFriction
	void SetFriction( float torque );

	// Note: Moves all of it at once, turning around its pelvis
	void SetVelocity( const Vec3& linear, const Vec3& angular );

	float GetFastest() const;

	// Note: Its model, with each bone where its body is
	void DrawModel( const Color& color ) const;

private:
	// Note: Their pose is the model's, as all the shapes are in its space
	struct Part
	{
		RigidBody        body;
		CompoundCollider collider;
	};

	PhysicsWorld&              m_World;
	std::vector<unique<Part>>  m_Parts;
	std::vector<unique<Joint>> m_Joints;
};
