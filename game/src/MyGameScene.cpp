#include "MyGameScene.h"
#include <cmath>
#include <imgui.h>
#include <iostream>


void MyGameScene::OnInit() {
    AddGroundPlane(0.0f, Scene::Material::Lambert(Scene::Color::Gray()));

    AddPlane(Vector(10.f, 1.f, 0.f, 0.f), Scene::Material::Lambert(Scene::Color::Cyan()));
    AddPlane(Vector(10.f, -1.f, 0.f, 0.f), Scene::Material::Lambert(Scene::Color::Green()));

    m_sphereId = AddSphere(TriVector::Point(5.0f, 1.0f, 0.0f), 1.0f, Scene::Material::Metal(Scene::Color::Red()));
    m_sphereId2 = AddSphere(TriVector::Point(5.0f, 1.0f, 0.0f), 1.0f, Scene::Material::Metal(Scene::Color::Red()));
    m_sphereId4 = AddSphere(TriVector::Point(5.0f, 1.0f, 0.0f), 1.0f, Scene::Material::Metal(Scene::Color::Red()));

    const uint32_t meshId = LoadMesh("pheasant.obj", "pheasant.png");  // From game/resources
    const uint32_t pheasantId = AddMeshInstance(meshId, m_PheasantPosition, "pheasant");
    GetInstance(pheasantId)->scale = 0.25f;

    AddPointLight(TriVector::Point(5.0f, 10.0f, 5.0f), Scene::Color::White(), 1.5f, 50.0f);

}

void MyGameScene::OnUpdate(float deltaTime) {
    m_time += deltaTime;
    const BiVector yAxis = BiVector::LineFromPoints(0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    const Motor rotation = Motor::Rotation(Angle::FromRadians(m_orbit.yaw + static_cast<float>(std::numbers::pi)), yAxis);



    //create a motor moving that applies a transformation in corresponding direction, taking into account the yaw of the camera
    Motor Movement{Motor::Translation(0,0,0)};
    if (m_MovingForward) {
        
        Movement += Motor::Translation(-deltaTime * m_PheasantSpeed * sinf(m_orbit.yaw), 0.f, -deltaTime * m_PheasantSpeed * cosf(m_orbit.yaw));
        
    }
    if (m_MovingBackward) {
        Movement += Motor::Translation(-deltaTime * m_PheasantSpeed * sinf(m_orbit.yaw + static_cast<float>(std::numbers::pi)), 0.f,-deltaTime * m_PheasantSpeed * cosf(m_orbit.yaw + static_cast<float>(std::numbers::pi)));
        
    }
    if (m_MovingRight) {
        Movement +=  Motor::Translation(-deltaTime * m_PheasantSpeed * sinf(m_orbit.yaw - 0.5f*static_cast<float>(std::numbers::pi)), 0.f, -deltaTime * m_PheasantSpeed * cosf(m_orbit.yaw - 0.5f * static_cast<float>(std::numbers::pi)));
        
    }
    if (m_MovingLeft) {
        Movement += Motor::Translation(-deltaTime * m_PheasantSpeed * sinf(m_orbit.yaw + 0.5f * static_cast<float>(std::numbers::pi)), 0.f, -deltaTime * m_PheasantSpeed * cosf(m_orbit.yaw + 0.5f * static_cast<float>(std::numbers::pi)));
        
    }

    m_PheasantPosition = (ApplyMotor(Movement, m_PheasantPosition));
    //std::cout << m_PheasantPosition << std::endl;

    // Every transformation is a sandwich with a motor: M X ~M
    if (Scene::Sphere* sphere = GetSphere(m_sphereId)) {
        sphere->center = ApplyMotor(rotation, TriVector::Point(5.0f, 1.0f, 0.0f));
    }
    
    
    auto normalisedPosition = m_PheasantPosition.Normalized();

    int index{};

    float closestDistanceToWall{m_orbit.distance};

    for (auto& plane : GetSceneData().planes) {
        auto normalizedPlane = plane.plane.Normalized();

        //get distance to a plane, used for collision
        auto distanceToPlane = abs(flyfish::GA::HodgeDual(
            flyfish::GA::HodgeDual(normalisedPosition)^ flyfish::GA::HodgeDual(normalizedPlane)
        ));
        
        
        TriVector normalDirection{ PlaneNormal(plane.plane)};

        
        TriVector pointOnPlane{ ClosestPointOnPlane(plane.plane, normalisedPosition) };

        //transform the closest point on plane in direction of planes normal
        Motor offsetMotor = TranslationMotor(normalDirection * 5.f);
        TriVector normalOffsetPoint{ApplyMotor(offsetMotor, pointOnPlane)};
        
        
        DrawDebugLine( pointOnPlane, normalOffsetPoint, Scene::Color::Red());


    }
    std::cout << "Real Camera distance: " << m_orbit.distance << std::endl;

    DrawDebugPoint(m_PheasantPosition);
    
    
    DrawDebugLine(yAxis, 5.0f, Scene::Color::Yellow());  // Debug lines are cleared before every OnUpdate

    if (MeshInstance* pheasant = FindInstance("pheasant")) {
        const Motor hop = Motor::Translation(m_PheasantPosition.e032(), std::abs(std::sin(3.0f * m_time)), m_PheasantPosition.e021());
        pheasant->transform = hop * rotation;  // The rightmost motor acts first: turn, then hop

    }
}

void MyGameScene::OnInput(const Input& input) {
    m_MovingForward = false;
    m_MovingBackward = false;
    m_MovingLeft = false;
    m_MovingRight = false;

    m_orbit.target = m_PheasantPosition;
    

    m_orbit.HandleInput(input);  // Right-drag orbits, scrolling zooms
    DetermineCameraDistance();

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

void MyGameScene::DetermineCameraDistance(){
    float closestDistanceToWall{ m_orbit.distance };
    for (const auto& plane : GetSceneData().planes) {
        auto normalizedPlane = plane.plane.Normalized();

        BiVector cameraLine = BiVector::LineFromPoints(m_orbit.target.Normalized(), m_orbit.Eye().Normalized()).Normalized();
        TriVector CameraIntersetionWithPlane{
            flyfish::GA::Outer(cameraLine, normalizedPlane)
        };

        if (CameraIntersetionWithPlane.e123() != 0.f) {
            CameraIntersetionWithPlane = CameraIntersetionWithPlane.Normalized();
        }

        float TargetToIntersection{
            flyfish::GA::Join(m_orbit.target.Normalized(), CameraIntersetionWithPlane).Norm()
        };

        if (TargetToIntersection < closestDistanceToWall) {
            //determine whether the angle between camera line and normal of the plane is greater than 90 degrees
            auto normalResult = flyfish::GA::Inner(PlaneNormal(normalizedPlane), cameraLine);
            if (normalResult.e0() <= 0.f) {
                m_orbit.distance = TargetToIntersection - 0.1f;
            }
            //auto value = direction.e1() + direction.e2() + direction.e3();


        }
    }
}