#include "MyGameScene.h"
#include <cmath>
#include <imgui.h>
#include <iostream>


void MyGameScene::OnInit() {
    AddGroundPlane(0.0f, Scene::Material::Lambert(Scene::Color::Gray()));

    AddPlane(Vector(10.f, 1.f, 0.f, 0.f), Scene::Material::Lambert(Scene::Color::Cyan()));

    m_sphereId = AddSphere(TriVector::Point(5.0f, 1.0f, 0.0f), 1.0f, Scene::Material::Metal(Scene::Color::Red()));

    const uint32_t meshId = LoadMesh("pheasant.obj", "pheasant.png");  // From game/resources
    const uint32_t pheasantId = AddMeshInstance(meshId, m_PheasantPosition, "pheasant");
    GetInstance(pheasantId)->scale = 0.25f;

    AddPointLight(TriVector::Point(5.0f, 10.0f, 5.0f), Scene::Color::White(), 1.5f, 50.0f);
}

void MyGameScene::OnUpdate(float deltaTime) {
    m_time += deltaTime;
    const BiVector yAxis = BiVector::LineFromPoints(0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    const Motor rotation = Motor::Rotation(Angle::FromRadians(m_orbit.yaw + static_cast<float>(std::numbers::pi)), yAxis);

    Motor Movement{Motor::Translation(0,0,0)};

    if (m_MovingForward) {
        //create a motor moving forward in relation to the camera yaw and apply it to the m_pheasant position
        Movement += Motor::Translation(-deltaTime * m_PheasantSpeed * sinf(m_orbit.yaw), 0.f, -deltaTime * m_PheasantSpeed * cosf(m_orbit.yaw));
        
    }
    if (m_MovingBackward) {
        //create a motor moving forward in relation to the camera yaw and apply it to the m_pheasant position
        Movement += Motor::Translation(-deltaTime * m_PheasantSpeed * sinf(m_orbit.yaw + static_cast<float>(std::numbers::pi)), 0.f,-deltaTime * m_PheasantSpeed * cosf(m_orbit.yaw + static_cast<float>(std::numbers::pi)));
        
    }
    if (m_MovingRight) {
        //create a motor moving forward in relation to the camera yaw and apply it to the m_pheasant position
        Movement +=  Motor::Translation(-deltaTime * m_PheasantSpeed * sinf(m_orbit.yaw - 0.5f*static_cast<float>(std::numbers::pi)), 0.f, -deltaTime * m_PheasantSpeed * cosf(m_orbit.yaw - 0.5f * static_cast<float>(std::numbers::pi)));
        
    }
    if (m_MovingLeft) {
        //create a motor moving forward in relation to the camera yaw and apply it to the m_pheasant position
        Movement += Motor::Translation(-deltaTime * m_PheasantSpeed * sinf(m_orbit.yaw + 0.5f * static_cast<float>(std::numbers::pi)), 0.f, -deltaTime * m_PheasantSpeed * cosf(m_orbit.yaw + 0.5f * static_cast<float>(std::numbers::pi)));
        
    }

    m_PheasantPosition = (ApplyMotor(Movement, m_PheasantPosition));
    std::cout << m_PheasantPosition << std::endl;

    // Every transformation is a sandwich with a motor: M X ~M
    if (Scene::Sphere* sphere = GetSphere(m_sphereId)) {
        sphere->center = ApplyMotor(rotation, TriVector::Point(5.0f, 1.0f, 0.0f));
    }
    if (MeshInstance* pheasant = FindInstance("pheasant")) {
        const Motor hop = Motor::Translation(m_PheasantPosition.e032(), std::abs(std::sin(3.0f * m_time)), m_PheasantPosition.e021());
        pheasant->transform = hop * rotation;  // The rightmost motor acts first: turn, then hop
        
    }
    DrawDebugLine(yAxis, 5.0f, Scene::Color::Yellow());  // Debug lines are cleared before every OnUpdate
}

void MyGameScene::OnInput(const Input& input) {
    m_MovingForward = false;
    m_MovingBackward = false;
    m_MovingLeft = false;
    m_MovingRight = false;

    m_orbit = { m_PheasantPosition, m_orbit.yaw, m_orbit.pitch, m_orbit.distance, m_orbit.minDistance, m_orbit.maxDistance, m_orbit.sensitivity };

    m_orbit.HandleInput(input);  // Right-drag orbits, scrolling zooms
    SetCamera(m_orbit.Eye(), m_orbit.target);
    if (input.WasPressed(Key::R)) m_time = 0.0f;

    if (input.IsDown(Key::W)) {
        m_MovingForward = true;
    }
    if (input.IsDown(Key::S)) {
        m_MovingBackward = true;
    }
    if (input.IsDown(Key::A)) {
        m_MovingLeft = true;
    }
    if (input.IsDown(Key::D)) {
        m_MovingRight = true;
    }
    
}

void MyGameScene::OnGui() {
    ImGui::Begin("My Scene");
    ImGui::Text("FPS: %.1f", GetFPS());
    ImGui::End();
}