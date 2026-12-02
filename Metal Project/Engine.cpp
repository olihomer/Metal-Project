//
//  Engine.cpp
//  Metal Project
//
//  Created by Oliver Homer on 29/10/2026.
//

#include "Engine.hpp"
#include "Transform.hpp"
#include "Matrix4x4.h"
#include "Matrix3x3.hpp"



void Engine::RunApp()
{
    std::cout << "RunApp()" << std::endl;
    
    loadMeshAsset("cuboid_2x4x6.obj", "cuboid", 1.0);
    loadMeshAsset("sphere.obj", "sphere", 1.0);


    std::vector<ECS::Handle<ECS::Entity>> entities;
    entities.resize(50);
    
    
    for(int i = 0; i < 10; i++)
    {
        entities[i] = world_.newEntity("Entity");
        world_.addComponent<Mesh>(entities[i],getMeshReference("sphere"));
        world_.addComponent<RigidBody>(entities[i],getPhysics("sphere"),MotionType::Dynamic,2);
        world_.addComponent<Transform>(entities[i],Vector3D(rand()%5,5+(i*5),rand()%5));
        auto* trans = world_.getComponent<Transform>(entities[i]);
        trans->rotation_.setRotationAroundAxis(rand()%90 * DEG_RAD, Vector3D(rand()%10/10.0f,rand()%10/10.0f,rand()%10/10.0f));
        auto* rb = world_.getComponent<RigidBody>(entities[i]);
        rb->setCollider(ColliderType::Sphere,2.0f);
    }
    
    for(int i = 10; i < 20; i++)
    {
        entities[i] = world_.newEntity("Entity");
        world_.addComponent<Mesh>(entities[i],getMeshReference("cuboid"));
        world_.addComponent<RigidBody>(entities[i],getPhysics("cuboid"),MotionType::Dynamic,1);
        world_.addComponent<Transform>(entities[i],Vector3D(rand()%5,5+(i*5),rand()%5));
        auto* trans = world_.getComponent<Transform>(entities[i]);
        trans->rotation_.setRotationAroundAxis(rand()%90 * DEG_RAD, Vector3D(rand()%10/10.0f,rand()%10/10.0f,rand()%10/10.0f));
        auto* rb = world_.getComponent<RigidBody>(entities[i]);
        rb->setCollider(ColliderType::Cuboid,0,1.0f,2.0f,3.0f);
    }
    


    
    auto groundPlane = world_.newEntity("Ground");
    world_.addComponent<Transform>(groundPlane, Vector3D(0,0,0));
    world_.addComponent<RigidBody>(groundPlane,MotionType::Static);
    auto* groundRB = world_.getComponent<RigidBody>(groundPlane);

    groundRB->setCollider(ColliderType::GroundPlane);
    

}


void Engine::Update(double dt)
{
    //Physics

    dt = std::clamp(dt, 0.0, 0.25);
    
    accumulator_ += dt;
    
    constexpr double fixedStep = 1.0 / 60.0;

    while(accumulator_ >= fixedStep)
    {
        physicsSystem_.updatePhysics(world_, fixedStep);
        accumulator_ -= fixedStep;
    }

    //Input
    
    Camera* camera = world_.getCamera();
    
    if(inputSystem_.isKeyDown(13))
        camera->Translate(MOVEMENT_SPEED, camera->getForward());
    
    if(inputSystem_.isKeyDown(1))
        camera->Translate(-MOVEMENT_SPEED, camera->getForward());
    
    if(inputSystem_.isKeyDown(0))
        camera->Translate(-MOVEMENT_SPEED, camera->getRight());
    
    if(inputSystem_.isKeyDown(2))
        camera->Translate(MOVEMENT_SPEED, camera->getRight());
    
    if(inputSystem_.isKeyDown(53))
        requestQuit();
}




void Engine::KeyUp(int keyCode)
{
    inputSystem_.keyUp(keyCode);
}

void Engine::KeyDown(int keyCode)
{
    inputSystem_.keyDown(keyCode);
}

void Engine::MouseMoved(float dx, float dy)
{
    Camera* camera = world_.getCamera();
    camera->Yaw(MOUSE_SENSITIVIY * dx);
    camera->Pitch(MOUSE_SENSITIVIY * dy);
}

void Engine::loadMeshAsset(std::string filename, std::string assetName, double scaleFactor)
{
    if(meshLookup_.find(assetName)!=meshLookup_.end())
    {
        throw std::runtime_error("Duplicate asset name");
    }
    MeshAsset temp(filename, assetName, scaleFactor);
    renderSystem_.prepareMeshBuffers(temp);
    meshAssets_.push_back(temp);
    meshLookup_[assetName] = meshAssets_.size() - 1;
}


std::pair<std::size_t,std::size_t> Engine::getMeshReference(std::string assetName)
{
    if(meshLookup_.find(assetName)==meshLookup_.end())
    {
        throw std::runtime_error("Asset name not found");
    }
    return std::pair<std::size_t,std::size_t>(meshLookup_[assetName],meshAssets_[meshLookup_[assetName]].gpuMeshIndex_);
}


MeshAsset::physics Engine::getPhysics(std::string assetName)
{
    if(meshLookup_.find(assetName)==meshLookup_.end())
    {
        throw std::runtime_error("Asset name not found");
    }
    return meshAssets_[meshLookup_[assetName]].physics_;
    
}
