#include "MyGameScene.h"
#include <cmath>
#include <imgui.h>
#include <iostream>


void MyGameScene::OnInit() {
    AddGroundPlane(0.0f, Scene::Material::Lambert(Scene::Color::Gray()));

    AddPlane(Vector(10.f, 1.f, 0.f, 0.f), Scene::Material::Lambert(Scene::Color::Cyan()));
    
    AddPlane(Vector(10.f, -1.f, 0.f, 0.f), Scene::Material::Lambert(Scene::Color::Green()));
    AddPlane(Vector(20.f, 0.f, 0.f, 1.f), Scene::Material::Lambert(Scene::Color::Red()));
    AddPlane(Vector(20.f, 0.f, 0.f, -1.f), Scene::Material::Lambert(Scene::Color::Yellow()));

    m_sphereId = AddSphere(TriVector::Point(5.0f, 1.0f, 0.0f), 1.0f, Scene::Material::Metal(Scene::Color::Red()));
    m_sphereId2 = AddSphere(TriVector::Point(5.0f, 1.0f, 0.0f), 1.0f, Scene::Material::Metal(Scene::Color::Red()));
    m_sphereId4 = AddSphere(TriVector::Point(5.0f, 1.0f, 0.0f), 1.0f, Scene::Material::Metal(Scene::Color::Red()));

    const uint32_t meshId = LoadMesh("pheasant.obj", "pheasant.png");  // From game/resources
    fumoMeshId = LoadMesh("fumo.obj", "fumo.png");
    const uint32_t pheasantId = AddMeshInstance(meshId, m_PheasantPosition, "pheasant");
    const uint32_t fumoId = AddMeshInstance(fumoMeshId, TriVector::Point(0.f, 0.f, 0.f), "fumo");
    GetInstance(pheasantId)->scale = 0.25f;
    GetInstance(fumoMeshId)->scale = 8.f;

    AddPointLight(TriVector::Point(5.0f, 10.0f, 5.0f), Scene::Color::White(), 1.5f, 50.0f);

}

void MyGameScene::OnUpdate(float deltaTime) {
    m_time += deltaTime;
    const BiVector yAxis = BiVector::LineFromPoints(0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    const Motor rotation = Motor::Rotation(Angle::FromRadians(m_orbit.yaw + static_cast<float>(std::numbers::pi)), yAxis);

    const Motor fumoMovement = Motor::Translation(m_FumoDirection.e032() * deltaTime, m_FumoDirection.e013() * deltaTime, m_FumoDirection.e021() * deltaTime);

    

    m_FumoPosition = ApplyMotor(fumoMovement, m_FumoPosition);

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

   

    // Every transformation is a sandwich with a motor: M X ~M
    if (Scene::Sphere* sphere = GetSphere(m_sphereId)) {
        sphere->center = ApplyMotor(rotation, TriVector::Point(5.0f, 1.0f, 0.0f));
    }
    
    
    auto normalisedPosition = m_PheasantPosition.Normalized();

    int index{};

    float closestDistanceToWall{std::numeric_limits<float>::max()};

    for (auto& plane : GetSceneData().planes) {
        auto normalizedPlane = plane.plane.Normalized();

        TriVector predictedNextPosition = ApplyMotor(Movement.Normalized(), m_PheasantPosition).Normalized();

        //get distance to a plane, used for collision
        auto distanceToPlane = abs(flyfish::GA::HodgeDual(
            flyfish::GA::HodgeDual(predictedNextPosition)^ flyfish::GA::HodgeDual(normalizedPlane)
        ));
        
        
        TriVector normalDirection{ PlaneNormal(plane.plane)};

        
        TriVector pointOnPlane{ ClosestPointOnPlane(plane.plane, normalisedPosition) };

        //transform the closest point on plane in direction of planes normal
        Motor offsetMotor = TranslationMotor(normalDirection * 5.f);
        TriVector normalOffsetPoint{ApplyMotor(offsetMotor, pointOnPlane)};
        
        DrawDebugLine(pointOnPlane, normalOffsetPoint, Scene::Color::Red());

        if (distanceToPlane < 2.f) {
            BiVector movementLine{ BiVector::LineFromPoints(normalisedPosition, predictedNextPosition)};

            if (movementLine.Norm() <= 0.00001) {
                continue;
            }
            
            movementLine.Normalize();

            auto projectedMovementOntoPlane = flyfish::GA::Inner(movementLine, normalizedPlane) ^ flyfish::GA::Inverse(normalizedPlane);

            DrawDebugLine(projectedMovementOntoPlane, 10.f);

            //construct an ideal line
            BiVector projectedLineDirection = BiVector{ projectedMovementOntoPlane.e23(), projectedMovementOntoPlane.e31(), projectedMovementOntoPlane.e12(),
                0.f, 0.f, 0.f };


            BiVector planeNormalBivector{ 0.f, 0.f, 0.f, normalDirection.e032(), normalDirection.e013(), normalDirection.e021() };

            //find how big is the difference between plane normal and movement direction by utilising dot product
            float dotNormalMovement = flyfish::GA::Inner(planeNormalBivector, movementLine);

            //find the angle between the plane normal and movement direction to scale the motor by
            auto angle = dotNormalMovement / (planeNormalBivector.Norm() * movementLine.Norm());


            //make a translation motor in direction of the projected line
            //deltaTime*speed/2.f is the amount of translation
            Motor m = 1 - (deltaTime * m_PheasantSpeed * angle / 2.f) * projectedLineDirection;

            Movement = m;

            
            
            std::cout << angle << std::endl;
            DrawDebugLine(m_PheasantPosition, pointOnPlane, Scene::Color::Gray());
        }
        
        


    }
    //std::cout << closestDistanceToWall << std::endl;

    DrawDebugPoint(m_PheasantPosition);
    
    
    DrawDebugLine(yAxis, 5.0f, Scene::Color::Yellow());  // Debug lines are cleared before every OnUpdate
    m_PheasantPosition = (ApplyMotor(Movement, m_PheasantPosition));

    if (MeshInstance* fumo = FindInstance("fumo")) {
        std::cout << m_FumoPosition << std::endl;
        const Motor translation = Motor::Translation(m_FumoPosition.e032(), m_FumoPosition.e013(), m_FumoPosition.e021());

        DrawDebugPoint(m_FumoPosition);

        fumo->transform = translation;
    }
    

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

    if (input.IsDown(Key::Q)) {
        RemoveMeshInstance(0);
    }
    
}

void MyGameScene::OnGui() {
    ImGui::Begin("My Scene");
    ImGui::Text("FPS: %.1f", GetFPS());
    ImGui::End();
}

void MyGameScene::DetermineCameraDistance(){
    //Determine how much camera needs to adjust
    //If the line intersects with a plane whose normal
    float closestDistanceToWall{ m_orbit.distance };
    for (const auto& plane : GetSceneData().planes) {
        auto normalizedPlane = plane.plane.Normalized();

        //construct a bivector following the direction from player position to camera position
        BiVector cameraLine = BiVector::LineFromPoints(m_orbit.target.Normalized(), m_orbit.Eye().Normalized()).Normalized();

        //find the point where the cameraLine intersects with a plane
        TriVector CameraIntersetionWithPlane{
            flyfish::GA::Outer(cameraLine, normalizedPlane)
        };

        if (CameraIntersetionWithPlane.e123() != 0.f) {
            CameraIntersetionWithPlane = CameraIntersetionWithPlane.Normalized();
        }

        //determine the distance from the camera target to the plane intersection
        float TargetToIntersection{
            flyfish::GA::Join(m_orbit.target.Normalized(), CameraIntersetionWithPlane).Norm()
        };

        if (TargetToIntersection < closestDistanceToWall) {
            //determine whether the angle between camera line and normal of the plane is greater than 90 degrees
            auto normalResult = flyfish::GA::Inner(PlaneNormal(normalizedPlane), cameraLine);
            //apply a small offset
            if (normalResult.e0() <= 0.f) {
                m_orbit.distance = TargetToIntersection - 0.1f;
            }
            

        }
    }
}