#include "MyGameScene.h"
#include <cmath>
#include <imgui.h>



void MyGameScene::OnInit() {
    AddGroundPlane(0.0f, Scene::Material::Lambert(Scene::Color::Gray()));
    m_sphereId = AddSphere(TriVector::Point(5.0f, 1.0f, 0.0f), 1.0f, Scene::Material::Metal(Scene::Color::Red()));

    const uint32_t meshId = LoadMesh("pheasant.obj", "pheasant.png");  // From game/resources
    const uint32_t pheasantId = AddMeshInstance(meshId, TriVector::Point(0.0f, 0.0f, 0.0f), "pheasant");
    GetInstance(pheasantId)->scale = 0.25f;

    AddPointLight(TriVector::Point(5.0f, 10.0f, 5.0f), Scene::Color::White(), 1.5f, 50.0f);
}

void MyGameScene::OnUpdate(float deltaTime) {
    m_time += deltaTime;
    const BiVector yAxis = BiVector::LineFromPoints(0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    const Motor rotation = Motor::Rotation(Angle::FromRadians(m_time), yAxis);

    // Every transformation is a sandwich with a motor: M X ~M
    if (Scene::Sphere* sphere = GetSphere(m_sphereId)) {
        sphere->center = ApplyMotor(rotation, TriVector::Point(5.0f, 1.0f, 0.0f));
    }
    if (MeshInstance* pheasant = FindInstance("pheasant")) {
        const Motor hop = Motor::Translation(0.0f, std::abs(std::sin(3.0f * m_time)), 0.0f);
        pheasant->transform = hop * rotation;  // The rightmost motor acts first: turn, then hop
    }
    DrawDebugLine(yAxis, 5.0f, Scene::Color::Yellow());  // Debug lines are cleared before every OnUpdate
}

void MyGameScene::OnInput(const Input& input) {
    m_orbit.HandleInput(input);  // Right-drag orbits, scrolling zooms
    SetCamera(m_orbit.Eye(), m_orbit.target);
    if (input.WasPressed(Key::R)) m_time = 0.0f;
}

void MyGameScene::OnGui() {
    ImGui::Begin("My Scene");
    ImGui::Text("FPS: %.1f", GetFPS());
    ImGui::End();
}