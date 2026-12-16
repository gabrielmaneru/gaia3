#pragma once

#include "labScene.h"

#include <core/types.h>
#include <physics/collider/collider.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>

#include <vector>

// Many bodies in a PhysicsWorld of their own, with the pairs it finds near and the contacts of those that touch
class ContactWorldScene : public LabScene
{
public:
	ContactWorldScene();
	~ContactWorldScene() override;

	const char* GetName() const override { return "Contacts in a world"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;

private:
	struct Object
	{
		RigidBody        body;
		unique<Collider> collider;
	};

	void Build();
	void Clear();

	// Note: The room has no walls, so the bodies turn around when they leave it
	void KeepInside();

	int  m_Count      = 60;
	bool m_bPaused    = false;
	bool m_bShowPairs = false;

	PhysicsWorld                m_World;
	std::vector<unique<Object>> m_Objects;

	// Note: Of the last step, in milliseconds
	float m_StepTime = 0.0f;
};
