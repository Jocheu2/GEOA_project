#pragma once

#include "GameScene.h"
#include "OrbitCamera.h"
#include <cstdint>

class MyGameScene : public GameScene {
public:
	explicit MyGameScene(const std::string& resourceDir) : GameScene(resourceDir) {}

protected:
	void OnInit() override;
	void OnUpdate(float deltaTime) override;
	void OnInput(const Input& input) override;
	void OnGui() override;

	void DetermineCameraDistance();
	

	OrbitCamera m_orbit{ TriVector::Point(0.0f, 2.0f, 0.0f), 0.0f, 0.3f, 20.0f, 5.0f, 60.0f };

	TriVector m_PheasantPosition{TriVector::Point(0.f,2.f,0.f)};

	float m_PheasantSpeed{ 20.f };

	uint32_t fumoMeshId{};
	TriVector m_FumoDirection{TriVector::Direction(1.0, 1.f, 1.f)};
	TriVector m_FumoPosition{ TriVector::Point(1.f, 0.f, 0.f)};

	uint32_t m_sphereId{ 0 };
	uint32_t m_sphereId2{ 1 };
	uint32_t m_sphereId4{ 2 };
	float m_time{ 0.0f };

	bool m_MovingForward{ false };
	bool m_MovingBackward{ false };
	bool m_MovingLeft{ false };
	bool m_MovingRight{ false };
};