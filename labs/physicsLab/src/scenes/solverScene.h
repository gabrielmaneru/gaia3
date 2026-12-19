#pragma once

#include "labScene.h"

#include <core/types.h>
#include <editor/physicsDraw.h>
#include <physics/collider/collider.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>

#include <vector>

// Bodies that fall, stack, slide and bounce in a PhysicsWorld of their own
class SolverScene : public LabScene
{
public:
	SolverScene();
	~SolverScene() override;

	const char* GetName() const override { return "Solver"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;

	// Note: Pushes the body under it
	void OnClicked( const Ray& ray ) override;

private:
	enum class Setup : u8
	{
		Stack,
		Towers,
		Pile,
		Hulls,
		Bounce,
		Slope,
		Cylinders,
		Mesh,
		Compounds,
		Locked,
		Rolling,
		Count
	};

	enum class Shapes : u8
	{
		Simple, // Spheres, boxes, capsules and cylinders
		Models, // The models' colliders
		Compounds
	};

	struct Object
	{
		RigidBody        body;
		unique<Collider> collider;
	};

	void Build();
	void Clear();
	void AddTower( float x, int count, float speed );
	void AddWalls();
	void BuildMesh();
	void BuildCylinders();
	void BuildLocked();
	void BuildRolling();
	void DrawRollingEnds() const;

	void    AddShapes( int count, float height, Shapes shapes );
	Object& AddObject( unique<Collider> collider, const RigidTransform& pose, BodyType type = BodyType::Dynamic );
	void    ThrowBall();

	Setup          m_Setup           = Setup::Stack;
	int            m_StackHeight     = 10;
	float          m_TowerSpeed      = 10.0f;
	int            m_PileCount       = 100;
	float          m_Friction        = 0.5f;
	float          m_Restitution     = 0.0f;
	float          m_RollingFriction = 0.01f;
	bool           m_bPaused         = false;
	bool           m_bShowCentroids  = false;
	bool           m_bInPieces       = false;
	float          m_Push            = 5.0f;
	SolverSettings m_SolverSettings  = {};

	// Note: The scene draws the colliders itself
	PhysicsDrawSettings m_DrawSettings;

	PhysicsWorld                m_World;
	std::vector<unique<Object>> m_Objects;

	// Note: Of the mesh, in world space. Empty in the other setups
	std::vector<Vec3> m_MeshPoints;

	// Note: Of the last step, in milliseconds
	float m_StepTime = 0.0f;
};
