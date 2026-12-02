//
//  PhysicsSystem.cpp
//  Metal Project
//
//  Created by Oliver Homer on 29/10/2026.
//

#include "PhysicsSystem.hpp"
#include "Matrix2x2.hpp"


void PhysicsSystem::updatePhysics(World& world, double dt)
{
    if(showDebug)std::cout << "updatePhysics " << dt << std::endl;
    
    integrateVelocities(world, dt);
    
    integratePositions(world, dt);

    contactManifolds_ = detectCollisions(world);
        
    if(contactManifolds_.size()>0)
    {
        solveContactsIterator(world, contactManifolds_, dt, 10);
        std::cout << "\n--- Penetration Check ---" << std::endl;
    }
    
    for(int i=0; i<4; i++)
    {
        auto temp = detectCollisions(world);
        if(temp.size()==0)break;
        correctPenetrations(world, temp);
    }
     
}


void PhysicsSystem::integrateVelocities(World& world, double dt)
{
    world.each<Transform,RigidBody>([&](ECS::Handle<ECS::Entity> entity, Transform& transform, RigidBody& rigidbody)
        {integrateEntityVelocities(transform,rigidbody,dt);});
}

void PhysicsSystem::integratePositions(World& world, double dt)
{
    world.each<Transform,RigidBody>([&](ECS::Handle<ECS::Entity> entity, Transform& transform, RigidBody& rigidbody)
        {integrateEntityPositions(transform,rigidbody,dt);});
}



void PhysicsSystem::integrateEntityPositions(Transform& transform, RigidBody& rigidbody, double dt)
{
    if(rigidbody.motionType_ == MotionType::Static)return;

    transform.position_ = transform.position_ + rigidbody.velocity * dt;

    Vector3Dd omega = rigidbody.angularVelocity;
    double speed = omega.magnitude();
    
    //update rotation position
    if(speed > 1e-6)
    {
        Vector3Dd axis = omega * (1.0 / speed);
        
        Quaternion deltaRotation;
        deltaRotation.setRotationAroundAxis(speed * dt, axis);
        
        transform.rotation_= deltaRotation * transform.rotation_;
        transform.rotation_.normalise();
    }
    
    //recompute inertia
    rigidbody.updateWorldInertia(transform.rotation_);
    //recompute angular velocity
    rigidbody.angularVelocity = rigidbody.angularMomentum * rigidbody.inverseWorldInertia;

    //track KE
    double transKE = 0.5 * rigidbody.mass * pow(rigidbody.velocity.magnitude(),2);
    double rotKE = 0.5 * Vector3Dd::dot(rigidbody.angularVelocity,rigidbody.angularMomentum);
    double totalKE = transKE + rotKE;
    
    if(showDebug)std::cout << "TransKE: " << transKE << " RotKE: " << rotKE << " TotalKE: " << totalKE << std::endl;
}

void PhysicsSystem::integrateEntityVelocities(Transform& transform, RigidBody& rigidbody, double dt)
{
    if(rigidbody.motionType_!=MotionType::Dynamic)return;
    //accumulate and apply forces
    ForceAccumulator forces = accumulateForces(transform, rigidbody, dt);
    
    Vector3D acceleration = forces.netForce * (1.0f/rigidbody.mass);
    
    if(showDebug){acceleration.print("Acceleration");
        transform.position_.print("Location");
    }
    
    //linear velocity
    rigidbody.velocity = rigidbody.velocity + acceleration * dt;
    
    //angular velocity
    rigidbody.updateWorldInertia(transform.rotation_);

    rigidbody.angularMomentum += forces.netTorque * dt;
    rigidbody.angularVelocity = rigidbody.angularMomentum * rigidbody.inverseWorldInertia;
    
    //applyDamping(rigidbody);
    
}


ForceAccumulator PhysicsSystem::accumulateForces(const Transform& transform, RigidBody& rigidbody, double dt) const
{
    ForceAccumulator forces;
    if(rigidbody.collider_.type_==ColliderType::GroundPlane)return forces;

    //gravity
    Vector3D gravityForce{};
    gravityForce = Vector3D(0,- gravity * rigidbody.mass,0);
    
    //air resistance
    float dragMagnitude = 0.5f * density * pow(rigidbody.velocity.magnitude(),2) * rigidbody.dragCoefficient * rigidbody.crossSectionArea;
    Vector3D dragDirection = rigidbody.velocity * -1.0f;
    dragDirection.normalize();

    Vector3D dragForce =  dragDirection * dragMagnitude;
    
    if(showDebug)
    {
        std::cout << "Gravity: " << gravityForce << std::endl;
        std::cout << "Drag: " << dragForce << std::endl;
    }
    
    forces.netForce = gravityForce + dragForce;

    return forces;
}


void PhysicsSystem::applyDamping(RigidBody &rigidbody) const
{
    if(std::abs(rigidbody.velocity.x_) < minVelocity)rigidbody.velocity.x_ = 0.0f;
    if(std::abs(rigidbody.velocity.y_) < minVelocity)rigidbody.velocity.y_ = 0.0f;
    if(std::abs(rigidbody.velocity.z_) < minVelocity)rigidbody.velocity.z_ = 0.0f;
    
}

void PhysicsSystem::correctPenetrations(World &world, std::vector<ContactManifold>& contactManifolds) const
{
    //iterate through contacts
    for(auto& contactManifold: contactManifolds)
    {
        if(!contactManifold.contacts.size())continue;
        auto& contact = contactManifold.deepestContact();
        if(showDebug || true) std::cout << "Penetration to correct: " << contact.penetrationDepth << " along normal " << contact.worldNormal << std::endl;
        if(contact.penetrationDepth<=0.0){std::cout<<"Skipping zero penetration"<<std::endl;continue;}
        auto* rb1 = contact.entity1.rigidbody;
        auto* rb2 = contact.entity2.rigidbody;
        auto* trans1 = contact.entity1.transform;
        auto* trans2 = contact.entity2.transform;
        
        trans1->position_.print("Position 1 before");
        trans2->position_.print("Position 2 before");
        std::cout << "Delta mag before " << (trans2->position_-trans1->position_).magnitude() << std::endl;
        
        auto adjustedPenetration = correctionFactor * std::max(0.0, contact.penetrationDepth - slop);
        
        auto correctionVector1 = (contact.worldNormal * adjustedPenetration) * ((rb1->invMass)/(rb1->invMass+rb2->invMass));
        auto correctionVector2 = (contact.worldNormal * -adjustedPenetration) * ((rb2->invMass)/(rb1->invMass+rb2->invMass));

        auto delta = trans2->position_ - trans1->position_;
        auto check = Vector3D::dot(contact.worldNormal,delta);
        if(check>0)throw std::runtime_error("reverse correction");
        
        if(correctionVector1.magnitude()>1.0f || correctionVector2.magnitude()>1.0f)throw std::runtime_error("runaway correction");
        
        trans1->position_ = trans1->position_ + correctionVector1;
        trans2->position_ = trans2->position_ + correctionVector2;
        
        correctionVector1.print("Correction 1");
        correctionVector2.print("Correction 2");
        trans1->position_.print("Position 1 after");
        trans2->position_.print("Position 2 after");
        std::cout << "Delta mag after " << (trans2->position_-trans1->position_).magnitude() << std::endl;

        
    }
}


std::vector<ContactManifold> PhysicsSystem::detectCollisions(World& world)
{
    std::vector<ContactManifold> contactManifolds;
    
    //put all candidate objects into a vector
    std::vector<CollisionCandidate> candidates;

    world.each<Transform,RigidBody>([&](ECS::Handle<ECS::Entity> entity, Transform& transform, RigidBody& rigidbody)
        {candidates.emplace_back(CollisionCandidate(entity,&rigidbody,&transform));});

    //iterate over pairs of candidates
    
    for(std::size_t i = 0; i + 1 < candidates.size(); i++)
        for(std::size_t j = i + 1; j < candidates.size(); j++)
        {
            auto& candidate1 = candidates[i];
            auto& candidate2 = candidates[j];
            auto type1 = candidate1.rigidbody->collider_.type_;
            auto type2 = candidate2.rigidbody->collider_.type_;
            if(candidate1.rigidbody->invMass == 0 && candidate2.rigidbody->invMass == 0)continue;
            
            //sphere to sphere
            if(type1 == ColliderType::Sphere && type2 == ColliderType::Sphere)
            {
                //check if colliding
                auto separationVector = candidate1.transform->position_ - candidate2.transform->position_;
                auto sumColliders = candidate1.rigidbody->collider_.r_ + candidate2.rigidbody->collider_.r_;
                
                if(separationVector.magnitude() < sumColliders + collisionThreshold)
                {
                    //populate contact struct
                    ContactManifold contactManifold;
                    Contact contact;
                    contact.entity1 = candidate1;
                    contact.entity2 = candidate2;
                    contact.penetrationDepth = std::max(0.0f,sumColliders - separationVector.magnitude());
                    contact.worldNormal = separationVector.getNormalized();
                    
                    //store the target normal separation velocity
                    double vn = Vector3D::dot(candidate2.rigidbody->velocity-candidate1.rigidbody->velocity,contact.worldNormal);
                    double e = 0.5 * (candidate1.rigidbody->elasticity + candidate2.rigidbody->elasticity);
                    contact.targetNormalVelocity = vn > bounceThreshold ? -e * vn: 0.0;

                    contact.worldLocation = candidate2.transform->position_ + (contact.worldNormal * candidate2.rigidbody->collider_.r_);
                    contactManifold.contacts.push_back(contact);
                    contactManifolds.push_back(contactManifold);
                    if(showDebug){
                        contact.worldLocation.print("Sphere-Sphere collision at world location: ");
                        std::cout << "Entities = " << i << " and " << j << std::endl;
                    }
                }
           
            }
            else if((type1 == ColliderType::Sphere && type2 == ColliderType::GroundPlane) || (type1 == ColliderType::GroundPlane && type2 == ColliderType::Sphere))
            {
                CollisionCandidate& ground = (type1 == ColliderType::Sphere) ? candidate2 : candidate1;
                CollisionCandidate& sphere = (type2 == ColliderType::Sphere) ? candidate2 : candidate1;

                auto separation = (sphere.transform->position_.y_ - sphere.rigidbody->collider_.r_) - ground.transform->position_.y_;

                //separation will be negative if penetration exists
                
                if(separation < collisionThreshold) //also captures objects that are close but not penetrating
                {
                    //populate contact struct
                    ContactManifold contactManifold;
                    Contact contact;
                    contact.entity1 = ground;
                    contact.entity2 = sphere;
                    contact.penetrationDepth = std::max(-separation,0.0f); //penetration depth is a positive number (or zero for no penetration)
                    contact.worldNormal = Vector3D(0,-1,0);
                    
                    //store the target normal separation velocity
                    double vn = Vector3D::dot(sphere.rigidbody->velocity,contact.worldNormal);
                    double e = 0.5 * (sphere.rigidbody->elasticity + ground.rigidbody->elasticity);
                    contact.targetNormalVelocity = vn > bounceThreshold ? -e * vn: 0.0;

                    contact.worldLocation = Vector3D(sphere.transform->position_.x_,ground.transform->position_.y_,sphere.transform->position_.z_);
                    contact.isRolling = true;
                    contactManifold.contacts.push_back(contact);
                    contactManifolds.push_back(contactManifold);
                    
                    if(showDebug){
                        contact.worldLocation.print("Sphere-ground collision at world location: ");
                        std::cout << "Entities = " << i << " and " << j << std::endl;
                    }
                }

            }
            else if(type1==ColliderType::Cuboid && type2==ColliderType::Cuboid)
            {
                //TO DO - PUT CUBOID IN THE COLLIDER TO MAKE THIS LESS CLUNKY
                Cuboid cuboid1{candidate1.transform ->position_,Vector3D(candidate1.rigidbody->collider_.x_,candidate1.rigidbody->collider_.y_,candidate1.rigidbody->collider_.z_),candidate1.transform->rotation_};
                Cuboid cuboid2{candidate2.transform ->position_,Vector3D(candidate2.rigidbody->collider_.x_,candidate2.rigidbody->collider_.y_,candidate2.rigidbody->collider_.z_),candidate2.transform->rotation_};
                
                ContactManifold contactManifold;
                contactManifold.contacts = cuboid1.isColliding(cuboid2); //get contacts (location and normals only) from cuboid collision detector
                if(contactManifold.contacts.size()>0)
                {
                    for(auto& contact: contactManifold.contacts) //fill in the missing contact fields
                    {
                        contact.entity1 = candidate1;
                        contact.entity2 = candidate2;
                        
                        auto vn1 = candidate1.rigidbody->velocity + Vector3Dd::cross(candidate1.rigidbody->angularVelocity,contact.worldLocation-candidate1.transform->position_);
                        auto vn2 = candidate2.rigidbody->velocity + Vector3Dd::cross(candidate2.rigidbody->angularVelocity,contact.worldLocation-candidate2.transform->position_);
                        
                        //double vn = Vector3D::dot(candidate2.rigidbody->velocity-candidate1.rigidbody->velocity,contact.worldNormal);
                        double vn = Vector3D::dot(vn2-vn1,contact.worldNormal);
                        
                        double e = 0.5 * (candidate1.rigidbody->elasticity + candidate2.rigidbody->elasticity);
                        contact.targetNormalVelocity = vn > bounceThreshold ? -e * vn: 0.0;
                    }
                    contactManifolds.push_back(contactManifold);
                }
            }
            else if((type1 == ColliderType::Cuboid && type2 == ColliderType::GroundPlane) || (type1 == ColliderType::GroundPlane && type2 == ColliderType::Cuboid))
            {
                CollisionCandidate& ground = (type1 == ColliderType::Cuboid) ? candidate2 : candidate1;
                CollisionCandidate& cuboid = (type2 == ColliderType::Cuboid) ? candidate2 : candidate1;
                
                auto groundNormalinR1 = Vector3D(0.0f,1.0f,0.0f) * cuboid.transform->rotation_.toMatrix3x3().transpose();
                
                auto verticalExtent = cuboid.rigidbody->collider_.x_ * abs(Vector3D::dot(Vector3D(1.0f,0,0),groundNormalinR1)) +
                                      cuboid.rigidbody->collider_.y_ * abs(Vector3D::dot(Vector3D(0,1.0f,0),groundNormalinR1)) +
                                      cuboid.rigidbody->collider_.z_ * abs(Vector3D::dot(Vector3D(0,0,1.0f),groundNormalinR1));
                
                if((cuboid.transform->position_.y_ - verticalExtent) < (ground.transform->position_.y_ + collisionThreshold))
                {
                    //cuboid is colliding with ground
                    
                    Cuboid cuboidCollider{cuboid.transform ->position_,Vector3D(cuboid.rigidbody->collider_.x_,cuboid.rigidbody->collider_.y_,cuboid.rigidbody->collider_.z_),cuboid.transform->rotation_};
                    Cuboid groundCollider{Vector3D(cuboid.transform->position_.x_,ground.transform->position_.y_-1.0f,cuboid.transform->position_.z_),Vector3D(10.0f,1.0f,10.0f),Quaternion()};
                                        
                    ContactManifold contactManifold;
                    contactManifold.contacts = groundCollider.isColliding(cuboidCollider); //get contacts (location and normals only) from cuboid collision detector
                    if(contactManifold.contacts.size()>0)
                    {
                        for(auto& contact: contactManifold.contacts) //fill in the missing contact fields
                        {
                            contact.entity1 = ground;
                            contact.entity2 = cuboid;
                            auto vn2 = cuboid.rigidbody->velocity + Vector3Dd::cross(cuboid.rigidbody->angularVelocity,contact.worldLocation-cuboid.transform->position_);

                            double vn = Vector3D::dot(vn2 - ground.rigidbody->velocity,contact.worldNormal);
                            double e = 0.5 * (ground.rigidbody->elasticity + cuboid.rigidbody->elasticity);
                            contact.targetNormalVelocity = vn > bounceThreshold ? -e * vn: 0.0;
                        }
                        contactManifolds.push_back(contactManifold);
                    }
                }
            }
            else if((type1 == ColliderType::Sphere && type2 == ColliderType::Cuboid) || (type1 == ColliderType::Cuboid && type2 == ColliderType::Sphere))
            {
                CollisionCandidate& sphere = (type1 == ColliderType::Cuboid) ? candidate2 : candidate1;
                CollisionCandidate& cuboid = (type2 == ColliderType::Cuboid) ? candidate2 : candidate1;
                
                //calculate closest point of cuboid to centre of sphere in cuboid coords
                
                auto p1p2World = cuboid.transform->position_ - sphere.transform->position_;
                auto r1 = cuboid.transform->rotation_.toMatrix3x3();
                auto sphereCenterCuboidCoords = (sphere.transform->position_ - cuboid.transform->position_) * r1.transpose();
                auto halfEdge = Vector3D(cuboid.rigidbody->collider_.x_,cuboid.rigidbody->collider_.y_,cuboid.rigidbody->collider_.z_);
                
                auto closestPointCuboidCoords = Vector3D::clamp(sphereCenterCuboidCoords, halfEdge * -1.0f, halfEdge);
                auto delta = sphereCenterCuboidCoords - closestPointCuboidCoords;
                double distanceSquared = Vector3D::dot(delta,delta);
                double maxDistance = sphere.rigidbody->collider_.r_ + collisionThreshold;
                if(distanceSquared < maxDistance)
                {
                    //cuboid and sphere are colliding
                    double distance = std::sqrt(distanceSquared);
                    auto normal = delta * (1/distance);
                    double penetration = std::max<double>(0,sphere.rigidbody->collider_.r_ - distance);
                    
                    //populate contact manifold
                    
                    ContactManifold contactManifold;
                    Contact contact;
                    contact.entity1 = sphere;
                    contact.entity2 = cuboid;
                    contact.penetrationDepth = penetration; //penetration depth is a positive number (or zero for no penetration)
                    contact.worldNormal = normal * cuboid.transform->rotation_.toMatrix3x3();
                    contact.worldLocation = closestPointCuboidCoords * cuboid.transform->rotation_.toMatrix3x3() + cuboid.transform->position_;
                    
                    //store the target normal separation velocity
                    auto vn2 = cuboid.rigidbody->velocity + Vector3Dd::cross(cuboid.rigidbody->angularVelocity,contact.worldLocation-cuboid.transform->position_);
                    
                    double vn = Vector3D::dot(vn2 - sphere.rigidbody->velocity,contact.worldNormal);
                    double e = 0.5 * (sphere.rigidbody->elasticity + cuboid.rigidbody->elasticity);
                    contact.targetNormalVelocity = vn > bounceThreshold ? -e * vn: 0.0;
                    
                    contactManifold.contacts.push_back(contact);
                    contactManifolds.push_back(contactManifold);
                    
                }
            }
            else
            {
                std::cout << "Collision type not supported yet" << std::endl;
            }
                    
        }
    return contactManifolds;
}

void PhysicsSystem::solveContactsIterator(World &world, std::vector<ContactManifold>& contactManifolds, double dt, int iterations)
{
    Vector3Dd totalL0,momentum0;
    double energy0;
    
    for(int i = 0; i < iterations; i++)
    {
        if(showDebug)std::cout << "Iteration " << i << " of " << iterations << ". Number of manifolds = " << contactManifolds.size() << std::endl;
        
        //iterate through contacts
        for(auto& contactManifold: contactManifolds)
        for(auto& contact: contactManifold.contacts)
        {
            auto rb1=contact.entity1.rigidbody;
            auto rb2=contact.entity2.rigidbody;

            //get  relative velocity (translational + angular) of the two contact points
            
            auto r1 = contact.worldLocation - contact.entity1.transform->position_; //vector from centre of mass to contact point
            auto r2 = contact.worldLocation - contact.entity2.transform->position_;
            
            auto vContact1 = Vector3Dd(rb1->velocity) + Vector3Dd::cross(rb1->angularVelocity,r1); //velocity at contact point
            auto vContact2 = Vector3Dd(rb2->velocity) + Vector3Dd::cross(rb2->angularVelocity,r2);

            auto vRel = vContact2 - vContact1; //relative velocity at contact point
            
            //normal impulse => angular and linear
                        
            float relativeNormalSpeed = Vector3D::dot(vRel,contact.worldNormal); // +ve means converging
            
            if(showDebug){
                rb1->velocity.print("rb1 v0");
                rb2->velocity.print("rb2 v0");
                
                totalL0 =
                Vector3Dd::cross(
                                 Vector3Dd(contact.entity1.transform->position_),
                                 Vector3Dd(rb1->velocity) * rb1->mass
                                 )
                + rb1->angularMomentum
                + Vector3Dd::cross(
                                   Vector3Dd(contact.entity2.transform->position_),
                                   Vector3Dd(rb2->velocity) * rb2->mass
                                   )
                + rb2->angularMomentum;
                
                momentum0 = rb1->velocity * rb1->mass + rb2->velocity * rb2->mass;
                energy0 = pow(rb1->velocity.magnitude(),2) * 0.5 * rb1->mass + pow(rb2->velocity.magnitude(),2) * 0.5 * rb2->mass + Vector3Dd::dot(rb1->angularMomentum,rb1->angularVelocity) * 0.5 + Vector3Dd::dot(rb2->angularMomentum,rb2->angularVelocity) * 0.5;
            }
            
            auto r1Xn = Vector3Dd::cross(r1, contact.worldNormal); //cross contact point with normal = lever arm
            auto r2Xn = Vector3Dd::cross(r2, contact.worldNormal);
            
            //calculate effective mass including effect rotational inertia at lever arm of contact
                        
            auto oneOverM = rb1->invMass + rb2->invMass + Vector3Dd::dot(r1Xn,rb1->inverseWorldInertia * r1Xn) + Vector3Dd::dot(r2Xn,rb2->inverseWorldInertia * r2Xn);
            auto effectiveMass = 1 / oneOverM; //effective mass
            
            auto deltaJn = ((relativeNormalSpeed - contact.targetNormalVelocity) * effectiveMass); //normal impulse
            
            if(showDebug){
                std::cout << "relative normal speed: " << relativeNormalSpeed << std::endl;
                std::cout << "target normal v" << contact.targetNormalVelocity << std::endl;
            }
            
            auto& accumulatedJn = contact.impulseAccumulator.normalLinear;
            double oldJn = accumulatedJn;
            
            accumulatedJn = std::max(0.0, oldJn + deltaJn);
            deltaJn = accumulatedJn - oldJn;
            
            auto Jn = contact.worldNormal * deltaJn;
            if(showDebug)std::cout << "Jn mag = " << Jn.magnitude()/contact.worldNormal.magnitude() << std::endl;
            
            rb1->velocity = rb1->velocity + (Jn * rb1->invMass); //update translational velocity
            rb2->velocity = rb2->velocity - (Jn * rb2->invMass);

            //tangential impulse => linear and angular
                        
            auto Vt = vRel - contact.worldNormal * Vector3Dd::dot(vRel,contact.worldNormal); //tangential component of relative velocity at contact point
            auto t = Vt.getNormalized(); //direction of tangent
            
            auto r1Xt = Vector3Dd::cross(r1,t);
            auto r2Xt = Vector3Dd::cross(r2,t);
            
            oneOverM = rb1->invMass + rb2->invMass + Vector3Dd::dot(r1Xt,rb1->inverseWorldInertia * r1Xt) + Vector3Dd::dot(r2Xt,rb2->inverseWorldInertia * r2Xt);
            effectiveMass = 1 / oneOverM; //effective mass
            
            auto mu = 0.5f * (rb1->mu + rb2->mu); //average friction coefficient
            
            auto& accumulatedJt = contact.impulseAccumulator.tangentialLinear;
            Vector3Dd oldJt = accumulatedJt;
            
            Vector3Dd deltaJt = t * -effectiveMass * Vt.magnitude();
            Vector3Dd newJt = oldJt + deltaJt;
            
            double maxFriction = mu * contact.impulseAccumulator.normalLinear;
            
            if(newJt.magnitude()> maxFriction) newJt = newJt.getNormalized() * maxFriction;
            Vector3Dd Jt = newJt - oldJt;
            
            accumulatedJt = newJt;
            
            rb1->velocity = rb1->velocity - (Jt * rb1->invMass); //update translational velocity
            rb2->velocity = rb2->velocity + (Jt * rb2->invMass);

            //spinning friction -> angular impulse
            
            auto relativeSpinSpeed = Vector3Dd::dot((rb2->angularVelocity - rb1->angularVelocity),contact.worldNormal);
            auto effectiveInverseInertia = Vector3Dd::dot(Vector3Dd(contact.worldNormal) * (rb1->inverseWorldInertia + rb2->inverseWorldInertia), Vector3Dd(contact.worldNormal));
            
            auto Js = -relativeSpinSpeed/effectiveInverseInertia;
            
            float muSpin = 0.5f * (rb1->muSpin + rb2->muSpin);
            constexpr float effectiveLength = 0.02f;
            auto maxSpin = contact.impulseAccumulator.normalLinear * muSpin * effectiveLength;
            
            auto& accumulatedJs = contact.impulseAccumulator.spinAngular;
            auto oldJs = accumulatedJs;
            
            accumulatedJs = std::clamp(oldJs + Js, -maxSpin, maxSpin);
            
            double deltaJs = accumulatedJs - oldJs;
      
            auto spinImpulse = contact.worldNormal * deltaJs; //angular impulse
            
            //rolling friction -> angular impulse
            Vector3Dd rollingImpulse{};
            
            if(contact.isRolling)
            {
                //is a sphere-ground collision. rb2 = the sphere
                auto rollingW = rb2->angularVelocity - contact.worldNormal * Vector3Dd::dot(rb2->angularVelocity,contact.worldNormal);
                
                auto& accumulatedJr = contact.impulseAccumulator.rollAngular;
                Vector3Dd oldJr = accumulatedJr;

                Vector3Dd Jr = rb2->worldInertia * rollingW * -1;
                Vector3Dd newJr = oldJr + Jr;
                
                float muRoll = 0.5f * (rb1->muRoll + rb2->muRoll);
                auto maxRoll = contact.impulseAccumulator.normalLinear * muRoll * rb2->collider_.r_;
                
                if(newJr.magnitude() > maxRoll) newJr  = newJr.getNormalized() * maxRoll;
                
                rollingImpulse = newJr - oldJr;
                accumulatedJr = newJr;
                
            }
            
            //combine impulses
            
            if(showDebug){
                std::cout << i << std::endl;
                rb2->velocity.print("rb2 v1");
            }
            
            auto torque1 = Vector3D::cross(Jt-Jn,r1); //calculate torques from total of normal and tangential linear impulses and radius
            auto torque2 = Vector3D::cross(Jt-Jn,r2);
            
            rb1->angularMomentum = rb1->angularMomentum + torque1 - spinImpulse - rollingImpulse; //apply torques and angular impulses to angular momentum
            rb2->angularMomentum = rb2->angularMomentum - torque2 + spinImpulse + rollingImpulse;
            
            rb1->angularVelocity = rb1->angularMomentum * rb1->inverseWorldInertia; //apply angular momentum to angular velocity
            rb2->angularVelocity = rb2->angularMomentum * rb2->inverseWorldInertia;
            
            if(showDebug){
                auto momentum1 = rb1->velocity * rb1->mass + rb2->velocity * rb2->mass;
                auto energy1 = pow(rb1->velocity.magnitude(),2) * 0.5 * rb1->mass + pow(rb2->velocity.magnitude(),2) * 0.5 * rb2->mass + Vector3Dd::dot(rb1->angularMomentum,rb1->angularVelocity) * 0.5 + Vector3Dd::dot(rb2->angularMomentum,rb2->angularVelocity) * 0.5;
                
                auto totalL1 =
                Vector3Dd::cross(
                                 Vector3Dd(contact.entity1.transform->position_),
                                 Vector3Dd(rb1->velocity) * rb1->mass
                                 )
                + rb1->angularMomentum
                + Vector3Dd::cross(
                                   Vector3Dd(contact.entity2.transform->position_),
                                   Vector3Dd(rb2->velocity) * rb2->mass
                                   )
                + rb2->angularMomentum;
                
                
                Jn.print("Jn");
                Jt.print("Jt");
                std::cout << "Tangential speed: " << Vt.magnitude() << '\n';
                std::cout << "Tangential effective mass: " << effectiveMass << '\n';
                std::cout << "Friction impulse magnitude: " << Jt.magnitude() << '\n';
                rb1->velocity.print("NewV1");
                rb2->velocity.print("NewV2");
                totalL0.print("Angular Momentum0");
                std::cout << "Mag = " << totalL0.magnitude() << std::endl;
                totalL1.print("Angular Momentum1");
                std::cout << "Mag = " << totalL1.magnitude() << std::endl;
                momentum0.print("Momentum0");
                std::cout << "Mag = " << momentum0.magnitude() << std::endl;
                momentum1.print("Momentum1");
                std::cout << "Mag = " << momentum1.magnitude() << std::endl;
                std::cout << "Energy0 = " << energy0 << std::endl;
                std::cout << "Energy1 = " << energy1 << std::endl;
            }
        }
    }
}



std::vector<Contact> Cuboid::isColliding(Cuboid &cuboid2)
{
    std::vector<Contact> contacts{};
    Cuboid& cuboid1 = *this;
    bool colliding = true;
    float minPenetration = MAXFLOAT;
    Vector3D minPenetrationNormal{};
    int minPenetrationIndex{};
    bool negativeNormal = false;
    
    //Candidate edges are just the half edge vectors, stored here in coordinates local to each cuboid
    
    std::array<Vector3D,3> edges1 = {Vector3D(cuboid1.halfEdge.x_,0,0),Vector3D(0,cuboid1.halfEdge.y_,0),Vector3D(0,0,cuboid1.halfEdge.z_)};
    std::array<Vector3D,3> edges2 = {Vector3D(cuboid2.halfEdge.x_,0,0),Vector3D(0,cuboid2.halfEdge.y_,0),Vector3D(0,0,cuboid2.halfEdge.z_)};
    std::array<std::string,15> descriptions = {"Cuboid 1 x face", "Cuboid 1 y face","Cuboid 1 z face","Cuboid 2 x face", "Cuboid 2 y face","Cuboid 2 z face","Edge cross xx","Edge cross xy","Edge cross xz","Edge cross yx","Edge cross yy","Edge cross yz","Edge cross zx","Edge cross zy","Edge cross zz"};
    
    auto R1 = cuboid1.rotation.toMatrix3x3();
    auto R2 = cuboid2.rotation.toMatrix3x3();
    auto R2inR1 = R2 * R1.transpose();
    auto R1inR2 = R1 * R2.transpose();

    auto p1 = cuboid1.p; //world coordinates
    auto p2 = cuboid2.p; //world coordinates
    Vector3D p1p2World = p2-p1; // vector from p1 to p2 in world coordinates
    Vector3D p1p2inR2 = p1p2World * R2.transpose(); // ...in cuboid2 coordinates
    Vector3D p1p2inR1 = p1p2World * R1.transpose(); // ...in cuboid1 coordinates

    
    std::array<Vector3D,15> normals; //all defined in cuboid1 coords
    
    for(int i=0;i<3;i++)
    {
        normals[i] = edges1[i].getNormalized();
        normals[i+3] = (edges2[i] * R2inR1).getNormalized();
        for(int j=0;j<3;j++)
            normals[6+(i*3)+j]=(Vector3D::cross(edges1[i].getNormalized(),edges2[j].getNormalized() * R2inR1)); //normalise later: need to check magnitude
    }
    
    for(int i=0; i<15;i++)
    {
        auto& normal = normals[i];
        if(normal.magnitude()<0.001f)continue;
        normal.normalize();
        
        //calculate half-extents along the normal
        
        auto r1 =    cuboid1.halfEdge.x_*abs(Vector3D::dot(Vector3D(1,0,0),normal)) +
        cuboid1.halfEdge.y_*abs(Vector3D::dot(Vector3D(0,1,0),normal)) +
        cuboid1.halfEdge.z_*abs(Vector3D::dot(Vector3D(0,0,1),normal));
        
        auto r2 =    cuboid2.halfEdge.x_*abs(Vector3D::dot(Vector3D(1,0,0),normal*R1inR2)) +
        cuboid2.halfEdge.y_*abs(Vector3D::dot(Vector3D(0,1,0),normal*R1inR2)) +
        cuboid2.halfEdge.z_*abs(Vector3D::dot(Vector3D(0,0,1),normal*R1inR2));
    
        //calculate intervals along the normal
        
        auto iMin1 = -r1;
        auto iMax1 = r1;
        auto iMin2 = Vector3D::dot(p1p2inR1,normal) - r2;
        auto iMax2 = Vector3D::dot(p1p2inR1,normal) + r2;
        
        if(showDebug)std::cout << "Intervals: " << iMin1 << "," << iMax1 << "  " << iMin2 << "," << iMax2 << std::endl;
        
        if(iMax2<iMin1 || iMin2>iMax1){
            if(showDebug){std::cout << "Normal index " << i << std::endl;
                std::cout<<"Separation = " << std::max(iMin1-iMax2,iMin2-iMax1) << std::endl;}
            colliding = false;
        }
        else
        {
            float penetration = std::min(iMax1-iMin2,iMax2-iMin1);
            if(penetration < minPenetration)
            {
                negativeNormal=false;
                minPenetration = penetration;
                minPenetrationIndex = i;
                minPenetrationNormal=normals[i];
                if(Vector3D::dot(minPenetrationNormal,p1p2inR1)<0){minPenetrationNormal = minPenetrationNormal * -1.0f;descriptions[i] += "(negative)";negativeNormal=true;}
            }
            if(showDebug){
                std::cout << "Normal index " << i << std::endl;
                std::cout << "Penetration = " << penetration << "\n" << std::endl;
            }
        }
    
    }
    
    if(colliding)
    {
        auto minPenetrationNormal2 = minPenetrationNormal * R1inR2 * -1.0f;

        std::cout << "\nMinimum penetration = " << minPenetration << " at normal " << minPenetrationNormal << " (index = " << minPenetrationIndex << ")" << std::endl;
        std::cout << "Normal corresponds to " << descriptions[minPenetrationIndex] << std::endl;
        std::cout << "Normal in cuboid 2 coordinates = " << minPenetrationNormal2 << std::endl;
    
        Vector3D va1{},vb1{},edge1{};
        Vector3D va2{},vb2{},edge2{};
        
        if(minPenetrationIndex>5) //edge-to-edge contact
        {
            //construct the cuboid 1 edge
            if(minPenetrationIndex/3<3) //x-axis edge
            {
                va1.x_ = 1.0f;
                va1.y_ = (minPenetrationNormal.y_ < 0) ? -1.0f : 1.0f;
                va1.z_ = (minPenetrationNormal.z_ < 0) ? -1.0f : 1.0f;
                va1 = Vector3D(va1.x_*cuboid1.halfEdge.x_,va1.y_*cuboid1.halfEdge.y_,va1.z_*cuboid1.halfEdge.z_);
                vb1 = Vector3D(-va1.x_,va1.y_,va1.z_);
            }
            else if(minPenetrationIndex/3<4) //y-axis edge
            {
                va1.y_ = 1.0f;
                va1.x_ = (minPenetrationNormal.x_ < 0) ? -1.0f : 1.0f;
                va1.z_ = (minPenetrationNormal.z_ < 0) ? -1.0f : 1.0f;
                va1 = Vector3D(va1.x_*cuboid1.halfEdge.x_,va1.y_*cuboid1.halfEdge.y_,va1.z_*cuboid1.halfEdge.z_);
                vb1 = Vector3D(va1.x_,-va1.y_,va1.z_);
            }
            else //z-axis edge
            {
                va1.z_ = 1.0f;
                va1.x_ = (minPenetrationNormal.x_ < 0) ? -1.0f : 1.0f;
                va1.y_ = (minPenetrationNormal.y_ < 0) ? -1.0f : 1.0f;
                va1 = Vector3D(va1.x_*cuboid1.halfEdge.x_,va1.y_*cuboid1.halfEdge.y_,va1.z_*cuboid1.halfEdge.z_);
                vb1 = Vector3D(va1.x_,va1.y_,-va1.z_);
            }

            std::cout << "Cuboid 1 edge = " << va1 << " to " << vb1 << std::endl;
            
            //construct the cuboid 2 edge
            if(minPenetrationIndex%3==0) //x-axis edge
            {
                va2.x_ = 1.0f;
                va2.y_ = (minPenetrationNormal2.y_ < 0) ? -1.0f : 1.0f;
                va2.z_ = (minPenetrationNormal2.z_ < 0) ? -1.0f : 1.0f;
                va2 = Vector3D(va2.x_*cuboid2.halfEdge.x_,va2.y_*cuboid2.halfEdge.y_,va2.z_*cuboid2.halfEdge.z_);
                vb2 = Vector3D(-va2.x_,va2.y_,va2.z_);
            }
            else if(minPenetrationIndex%3==1) //y-axis edge
            {
                va2.y_ = 1.0f;
                va2.x_ = (minPenetrationNormal2.x_ < 0) ? -1.0f : 1.0f;
                va2.z_ = (minPenetrationNormal2.z_ < 0) ? -1.0f : 1.0f;
                va2 = Vector3D(va2.x_*cuboid2.halfEdge.x_,va2.y_*cuboid2.halfEdge.y_,va2.z_*cuboid2.halfEdge.z_);
                vb2 = Vector3D(va2.x_,-va2.y_,va2.z_);
            }
            else //z-axis edge
            {
                va2.z_ = 1.0f;
                va2.x_ = (minPenetrationNormal2.x_ < 0) ? -1.0f : 1.0f;
                va2.y_ = (minPenetrationNormal2.y_ < 0) ? -1.0f : 1.0f;
                va2 = Vector3D(va2.x_*cuboid2.halfEdge.x_,va2.y_*cuboid2.halfEdge.y_,va2.z_*cuboid2.halfEdge.z_);
                vb2 = Vector3D(va2.x_,va2.y_,-va2.z_);
            }
            std::cout << "Cuboid 2 edge = " << va2 << " to " << vb2 << std::endl;

            //construct simultaneous equation - using cuboid 1 coordinate system
            
            auto d = va1 - (p1p2inR1 + va2 * R2inR1); //vector from cuboid 1 edge to cuboid 2 edge
            auto n1 = (vb1-va1).getNormalized(); // direction of edge1
            auto n2 = ((vb2-va2)*R2inR1).getNormalized(); //direction of edge 2
            auto n1n2 = Vector3D::dot(n1,n2);
                        
            //TODO - deal with near parallel edges
            
            Matrix2x2 solver{};
            Vector2D constants(Vector3D::dot(d,n2), Vector3D::dot(d,n1));
            solver.mat_[0][0] = -n1n2;
            solver.mat_[0][1] = -1;
            solver.mat_[1][0] = 1;
            solver.mat_[1][1] = n1n2;
            std::cout << "Determinant" << solver.getDeterminant() << std::endl;
            auto inverse = solver.getInverse();
            auto solution = constants * inverse;
            
            auto clampedX = std::clamp(solution.x_,0.0f,(vb1-va1).magnitude());
            if(clampedX!=solution.x_)solution.y_ = Vector3D::dot(d,n2) + n1n2 * clampedX;
            auto clampedY = std::clamp(solution.y_,0.0f,(vb2-va2).magnitude());
            if(clampedY!=solution.y_)solution.x_ = clampedY * n1n2 - Vector3D::dot(d,n1);
            
            Vector3D solution1 = (n1 * clampedX) + va1; // cuboid1 collision point in local coords
            Vector3D solution2 = (n2 * clampedY) + p1p2inR1 + va2*R2inR1; //cuboid2 collision point in cuboid1 local coords
            
            std::cout << "Cuboid 1 local coords - Solution 1: " << solution1 << " Solution 2: " << solution2 << std::endl;
            
            auto solution1World = cuboid1.p + solution1 * R1;
            auto solution2World = cuboid1.p + solution2 * R1;
            auto midSolutionWorld = (solution1World + solution2World) * 0.5f;
            
            std::cout << "World coords - Solution 1: " << solution1World << " Solution 2: " << solution2World << " Average: " << midSolutionWorld << std::endl;
            
            Contact contactA;
            contactA.worldLocation = midSolutionWorld;
            contactA.worldNormal = (minPenetrationNormal * R1) * -1.0f; //reverse to align with convention in contact solver
            contactA.penetrationDepth = minPenetration;
            contacts.push_back(contactA);
            
        }
        else
        {
            auto normal2 = (minPenetrationNormal * R1inR2) * -1.0f; //normal in cuboid 2 coords
            
            // determine reference cuboid and incident cuboid
            // everything happens in coord system of reference cuboid
            
            auto& referenceCuboid = (minPenetration<3) ? cuboid1 : cuboid2;
            auto& incidentCuboid = (minPenetration<3) ? cuboid2 : cuboid1;
            auto referenceOutwardsNormal = (minPenetration<3) ? minPenetrationNormal : normal2; //make sure we have normal in the right coordinate system
            auto translatedRefNormal = (minPenetration<3) ? normal2 : minPenetrationNormal;
            auto coordRotation = (minPenetration<3) ? R2inR1 : R1inR2;
            auto coordTranslation = (minPenetration<3) ? p1p2inR1 : (p1p2inR2 * -1.0f);
            auto refWorld = (minPenetration<3) ? R1 : R2;
            auto refPosition = (minPenetration<3) ? cuboid1.p : cuboid2.p;
            
            //construct reference face
            
            auto refFaceMax = referenceCuboid.halfEdge;
            auto refFaceMin = refFaceMax * -1.0f;
            Face refFace;
            
            if(minPenetrationIndex==0 || minPenetrationIndex==3) //x face
            {
                if(negativeNormal)refFaceMax.x_*=-1.0f;
                    else refFaceMin.x_*=-1.0f;
                refFace.vx[0] = Vector3D(refFaceMin.x_,refFaceMin.y_,refFaceMin.z_);
                refFace.vx[1] = Vector3D(refFaceMin.x_,refFaceMax.y_,refFaceMin.z_);
                refFace.vx[2] = Vector3D(refFaceMin.x_,refFaceMax.y_,refFaceMax.z_);
                refFace.vx[3] = Vector3D(refFaceMin.x_,refFaceMin.y_,refFaceMax.z_);
            }
            else if(minPenetrationIndex==1 || minPenetrationIndex==4) //y face
            {
                if(negativeNormal)refFaceMax.y_*=-1.0f;
                    else refFaceMin.y_*=-1.0f;
                refFace.vx[0] = Vector3D(refFaceMin.x_,refFaceMin.y_,refFaceMin.z_);
                refFace.vx[1] = Vector3D(refFaceMax.x_,refFaceMin.y_,refFaceMin.z_);
                refFace.vx[2] = Vector3D(refFaceMax.x_,refFaceMin.y_,refFaceMax.z_);
                refFace.vx[3] = Vector3D(refFaceMin.x_,refFaceMin.y_,refFaceMax.z_);
            }
            else //z face
            {
                if(negativeNormal)refFaceMax.z_*=-1.0f;
                    else refFaceMin.z_*=-1.0f;
                refFace.vx[0] = Vector3D(refFaceMin.x_,refFaceMin.y_,refFaceMin.z_);
                refFace.vx[1] = Vector3D(refFaceMin.x_,refFaceMax.y_,refFaceMin.z_);
                refFace.vx[2] = Vector3D(refFaceMax.x_,refFaceMax.y_,refFaceMin.z_);
                refFace.vx[3] = Vector3D(refFaceMax.x_,refFaceMin.y_,refFaceMin.z_);
            }
            
            // construct incident face
            
            auto maxComponent = std::max({translatedRefNormal.getAbs().x_,translatedRefNormal.getAbs().y_,translatedRefNormal.getAbs().z_});
            auto incidentOutwardsNormal = Vector3D(abs(translatedRefNormal.x_)==maxComponent?(translatedRefNormal.x_/abs(translatedRefNormal.x_)):0,
                                                   abs(translatedRefNormal.y_)==maxComponent?(translatedRefNormal.y_/abs(translatedRefNormal.y_)):0,
                                                   abs(translatedRefNormal.z_)==maxComponent?(translatedRefNormal.z_/abs(translatedRefNormal.z_)):0);
            
            auto incFaceMax = incidentCuboid.halfEdge;
            auto incFaceMin = incFaceMax * -1.0f;
            Face incFace;
            
            if(incidentOutwardsNormal.x_!=0) //x face
            {
                if(incidentOutwardsNormal.x_<0)incFaceMax.x_*=-1.0f;
                    else incFaceMin.x_*=-1.0f;
                incFace.vx[0] = Vector3D(incFaceMin.x_,incFaceMin.y_,incFaceMin.z_);
                incFace.vx[1] = Vector3D(incFaceMin.x_,incFaceMax.y_,incFaceMin.z_);
                incFace.vx[2] = Vector3D(incFaceMin.x_,incFaceMax.y_,incFaceMax.z_);
                incFace.vx[3] = Vector3D(incFaceMin.x_,incFaceMin.y_,incFaceMax.z_);
            }
            else if(incidentOutwardsNormal.y_!=0) //y face
            {
                if(incidentOutwardsNormal.y_<0)incFaceMax.y_*=-1.0f;
                    else incFaceMin.y_*=-1.0f;
                incFace.vx[0] = Vector3D(incFaceMin.x_,incFaceMin.y_,incFaceMin.z_);
                incFace.vx[1] = Vector3D(incFaceMax.x_,incFaceMin.y_,incFaceMin.z_);
                incFace.vx[2] = Vector3D(incFaceMax.x_,incFaceMin.y_,incFaceMax.z_);
                incFace.vx[3] = Vector3D(incFaceMin.x_,incFaceMin.y_,incFaceMax.z_);
            }
            else //z face
            {
                if(incidentOutwardsNormal.z_<0)incFaceMax.z_*=-1.0f;
                    else incFaceMin.z_*=-1.0f;
                incFace.vx[0] = Vector3D(incFaceMin.x_,incFaceMin.y_,incFaceMin.z_);
                incFace.vx[1] = Vector3D(incFaceMin.x_,incFaceMax.y_,incFaceMin.z_);
                incFace.vx[2] = Vector3D(incFaceMax.x_,incFaceMax.y_,incFaceMin.z_);
                incFace.vx[3] = Vector3D(incFaceMax.x_,incFaceMin.y_,incFaceMin.z_);
            }
            
            //convert incident face to reference face coords
       
            incFace = incFace * coordRotation + coordTranslation;

            //we have our two faces: send them for Sutherland-Hodgman clipping
            
            
            clipSutherlandHodgman(refFace, incFace, referenceOutwardsNormal, incidentOutwardsNormal * coordRotation, refWorld, refPosition);
        
            
            
            
            
            
            // count zeroes to figure out whether normal is perpendicular with one or more cuboid2 axes
            int countZeroes = 0;
            
            bool zeroX = (std::abs(normal2.x_)<1e-6);
            bool zeroY = (std::abs(normal2.y_)<1e-6);
            bool zeroZ = (std::abs(normal2.z_)<1e-6);
            
            
            if(zeroX) countZeroes++;
            if(zeroY) countZeroes++;
            if(zeroZ) countZeroes++;
            
            if(countZeroes==0) //vertex collision
            {
                if(minPenetrationIndex>2) //means that it is a cuboid2 face collision, which is opposite to the code below
                {
                    std::cout << "RECURSION!" << std::endl;
                    auto contact = cuboid2.isColliding(cuboid1); //so call the function the other way round
                    contact[0].worldNormal = contact[0].worldNormal * -1.0f;
                    return contact;
                }
                
                Vector3D vertex = Vector3D(cuboid2.halfEdge.x_ * (normal2.x_>0?1.0f:-1.0f),
                                           cuboid2.halfEdge.y_ * (normal2.y_>0?1.0f:-1.0f),
                                           cuboid2.halfEdge.z_ * (normal2.z_>0?1.0f:-1.0f));
                Vector3D solution2 = vertex + normal2 * -minPenetration;
                Vector3D solution2World = cuboid2.p + solution2 * R2;
                Vector3D solution1 = solution2 * R2inR1 + p1p2inR1;
                
                std::cout << "Collision with cuboid 2 vertex: " << vertex << std::endl;
                std::cout << "Cuboid 2 solution: " << solution2 << std::endl;
                std::cout << "Cuboid 1 solution: " << solution1 << std::endl;
                std::cout << "World solution: " << solution2World << std::endl;
                
                Contact contactA;
                contactA.worldLocation = solution2World;
                contactA.worldNormal = (minPenetrationNormal * R1) * -1.0f; //reverse to align with convention in contact solver
                contactA.penetrationDepth = minPenetration;
                contacts.push_back(contactA);
                
            }
            
            if(countZeroes==1) //edge collision
            {
                if(minPenetrationIndex>2) //means that it is a cuboid2 face collision, which is opposite to the code below
                {
                    std::cout << "RECURSION!" << std::endl;
                    auto contact = cuboid2.isColliding(cuboid1); //so call the function the other way round
                    for(auto &c: contact)c.worldNormal = c.worldNormal * -1.0f;
                    return contact;
                }
                
                //calculate vertices of cuboid2 edge based on direction of normal
                Vector3D vertex1 = Vector3D(cuboid2.halfEdge.x_ * (normal2.x_>0?1.0f:-1.0f),
                                           cuboid2.halfEdge.y_ * (normal2.y_>0?1.0f:-1.0f),
                                           cuboid2.halfEdge.z_ * (normal2.z_>0?1.0f:-1.0f));
                Vector3D vertex2 = vertex1;
                
                if(zeroX){vertex1.x_ = cuboid2.halfEdge.x_;vertex2.x_ = -cuboid2.halfEdge.x_;} //normal is perpendicular to cuboid2 x axis
                if(zeroY){vertex1.y_ = cuboid2.halfEdge.y_;vertex2.y_=-cuboid2.halfEdge.y_;}
                if(zeroZ){vertex1.z_ = cuboid2.halfEdge.z_;vertex2.z_=-cuboid2.halfEdge.z_;}

                std::cout << "Collision with cuboid 2 edge from: " << vertex1 << " to " << vertex2 << std::endl;

                //construct cuboid1 face to get contact points
                
                auto faceMax = cuboid1.halfEdge;
                auto faceMin = faceMax * -1.0f;
                
                if(minPenetrationIndex==0) //x face
                {
                    if(negativeNormal)faceMax.x_*=-1.0f;
                        else faceMin.x_*=-1.0f;
                }
                else if(minPenetrationIndex==1) //y face
                {
                    if(negativeNormal)faceMax.y_*=-1.0f;
                        else faceMin.y_*=-1.0f;
                }
                else if(minPenetrationIndex==2) //z face
                {
                    if(negativeNormal)faceMax.z_*=-1.0f;
                        else faceMin.z_*=-1.0f;
                }
                
                //min + max extent of face, convert to cuboid2 coords
                faceMin = faceMin * R1inR2 - p1p2inR2;
                faceMax = faceMax * R1inR2 - p1p2inR2;
                
                //clamp edge vertices to extent of face
                vertex1 = Vector3D::clamp(vertex1, faceMin, faceMax);
                vertex2 = Vector3D::clamp(vertex2, faceMin, faceMax);
                
                //translate clamped vertices halfway back to zero penetration
                vertex1 = vertex1 - normal2 * minPenetration * 0.5f;
                vertex2 = vertex2 - normal2 * minPenetration * 0.5f;
                
                std::cout << "Contact points (cuboid 2 coords): " << vertex1 << " and " << vertex2 << std::endl;

                auto vertex1Cuboid1 = vertex1 * R2inR1 + p1p2inR1;
                auto vertex2Cuboid1 = vertex2 * R2inR1 + p1p2inR1;
                
                std::cout << "Contact points (cuboid 1 coords): " << vertex1Cuboid1 << " and " << vertex2Cuboid1 << std::endl;

                Contact contactA;
                contactA.worldLocation = cuboid2.p + vertex1 * R2;
                contactA.worldNormal = (minPenetrationNormal * R1) * -1.0f; //reverse to align with convention in contact solver
                contactA.penetrationDepth = minPenetration;
                Contact contactB;
                contactB.worldLocation = cuboid2.p + vertex2 * R2;
                contactB.worldNormal = (minPenetrationNormal * R1) * -1.0f; //reverse to align with convention in contact solver
                contactB.penetrationDepth = minPenetration;
                
                std::cout << "Contacts (world coords)" << contactA.worldLocation << contactB.worldLocation << std::endl;
                
                contacts.push_back(contactA);
                contacts.push_back(contactB);
            }
            
            if(countZeroes==2) //face collision
            {
                std::cout << "face to face collision!" << std::endl;
                
                Vector3D contact1,contact2,contact3,contact4;
                
                //construct cuboid faces in local coords initially
                auto faceA1 = cuboid1.halfEdge;
                auto faceB1 = faceA1 * -1.0f;
                auto faceC1 = faceA1;
                auto faceD1 = faceB1;
                
                faceA1.print("A1 Check");
                faceB1.print("B1 Check");
                
                auto faceA2 = cuboid2.halfEdge;
                auto faceB2 = faceA2 * -1.0f;
                auto faceC2 = faceA2;
                auto faceD2 = faceB2;
                
                //construct cuboid2 first
                
                auto xdot = (Vector3D::dot(minPenetrationNormal2,Vector3D(1.0f,0.0f,0.0f)));
                auto ydot = (Vector3D::dot(minPenetrationNormal2,Vector3D(0.0f,1.0f,0.0f)));
                auto zdot = (Vector3D::dot(minPenetrationNormal2,Vector3D(0.0f,0.0f,1.0f)));
                
                if(abs(xdot)==std::max({abs(xdot),abs(ydot),abs(zdot)}))
                {
                    if(xdot!=abs(xdot))
                    {
                        faceA2.x_*=-1.0f; faceC2.x_*=-1.0f; faceB2.z_*=-1.0f;faceC2.z_*=-1.0f;
                    }
                    else
                    {
                        faceB2.x_*=-1.0f; faceD2.x_*=-1.0f; faceC2.z_*=-1.0f;faceD2.z_*=-1.0f;
                    }
                }
                
                if(abs(ydot)==std::max({abs(xdot),abs(ydot),abs(zdot)}))
                {
                    if(ydot!=abs(ydot))
                    {
                        faceA2.y_*=-1.0f; faceC2.y_*=-1.0f; faceB2.z_*=-1.0f;faceC2.z_*=-1.0f;
                    }
                    else
                    {
                        faceB2.y_*=-1.0f; faceD2.y_*=-1.0f; faceC2.z_*=-1.0f;faceD2.z_*=-1.0f;
                    }
                }
                
                if(abs(zdot)==std::max({abs(xdot),abs(ydot),abs(zdot)}))
                {
                    if(zdot!=abs(zdot))
                    {
                        faceA2.z_*=-1.0f; faceC2.z_*=-1.0f; faceB2.y_*=-1.0f;faceC2.y_*=-1.0f;
                    }
                    else
                    {
                        faceB2.z_*=-1.0f; faceD2.z_*=-1.0f; faceC2.y_*=-1.0f;faceD2.y_*=-1.0f;
                    }
                }
                
                std::cout << "Cuboid 2 face (own coords): " << faceA2 << faceB2 << faceC2 << faceD2 << std::endl;
                faceA2 = faceA2 * R2inR1 + p1p2inR1;
                faceB2 = faceB2 * R2inR1 + p1p2inR1;
                faceC2 = faceC2 * R2inR1 + p1p2inR1;
                faceD2 = faceD2 * R2inR1 + p1p2inR1;
                std::cout << "Cuboid 2 face (c1 coords): " << faceA2 << faceB2 << faceC2 << faceD2 << std::endl;
                
                //now cuboid 1
                
                if(minPenetrationIndex==0) //x face of cuboid1
                {
                    if(negativeNormal)
                    {
                        faceA1.x_*=-1.0f; faceC1.x_*=-1.0f; faceB1.z_*=-1.0f;faceC1.z_*=-1.0f;
                    }
                    else
                    {
                        faceB1.x_*=-1.0f; faceD1.x_*=-1.0f; faceC1.z_*=-1.0f;faceD1.z_*=-1.0f;
                    }
                    
                    std::cout << "Cuboid 1 face (own coords): " << faceA1 << faceB1 << faceC1 << faceD1 << std::endl;
                    
                    //clamp faces to each other
                    
                    auto minY1 = std::min({faceA1.y_,faceB1.y_,faceC1.y_,faceD1.y_});
                    auto minZ1 = std::min({faceA1.z_,faceB1.z_,faceC1.z_,faceD1.z_});
                    auto maxY1 = std::max({faceA1.y_,faceB1.y_,faceC1.y_,faceD1.y_});
                    auto maxZ1 = std::max({faceA1.z_,faceB1.z_,faceC1.z_,faceD1.z_});
                    
                    auto minY2 = std::min({faceA2.y_,faceB2.y_,faceC2.y_,faceD2.y_});
                    auto minZ2 = std::min({faceA2.z_,faceB2.z_,faceC2.z_,faceD2.z_});
                    auto maxY2 = std::max({faceA2.y_,faceB2.y_,faceC2.y_,faceD2.y_});
                    auto maxZ2 = std::max({faceA2.z_,faceB2.z_,faceC2.z_,faceD2.z_});
                    
                    contact1 = Vector3D(0.5f*(faceA1.x_+faceA2.x_),std::max(minY1,minY2),std::max(minZ1,minZ2));
                    contact2 = Vector3D(0.5f*(faceA1.x_+faceA2.x_),std::max(minY1,minY2),std::min(maxZ1,maxZ2));
                    contact3 = Vector3D(0.5f*(faceA1.x_+faceA2.x_),std::min(maxY1,maxY2),std::min(maxZ1,maxZ2));
                    contact4 = Vector3D(0.5f*(faceA1.x_+faceA2.x_),std::min(maxY1,maxY2),std::max(minZ1,minZ2));
                    
                }
                else if(minPenetrationIndex==1) //y face of cuboid1
                {
                    if(negativeNormal)
                    {
                        faceA1.y_*=-1.0f; faceC1.y_*=-1.0f; faceB1.z_*=-1.0f;faceC1.z_*=-1.0f;
                    }
                    else
                    {
                        faceB1.y_*=-1.0f; faceD1.y_*=-1.0f; faceC1.z_*=-1.0f;faceD1.z_*=-1.0f;
                    }
                    
                    std::cout << "Cuboid 1 face (own coords): " << faceA1 << faceB1 << faceC1 << faceD1 << std::endl;
                    
                    //clamp faces to each other
                    
                    auto minX1 = std::min({faceA1.x_,faceB1.x_,faceC1.x_,faceD1.x_});
                    auto minZ1 = std::min({faceA1.z_,faceB1.z_,faceC1.z_,faceD1.z_});
                    auto maxX1 = std::max({faceA1.x_,faceB1.x_,faceC1.x_,faceD1.x_});
                    auto maxZ1 = std::max({faceA1.z_,faceB1.z_,faceC1.z_,faceD1.z_});
                    
                    auto minX2 = std::min({faceA2.x_,faceB2.x_,faceC2.x_,faceD2.x_});
                    auto minZ2 = std::min({faceA2.z_,faceB2.z_,faceC2.z_,faceD2.z_});
                    auto maxX2 = std::max({faceA2.x_,faceB2.x_,faceC2.x_,faceD2.x_});
                    auto maxZ2 = std::max({faceA2.z_,faceB2.z_,faceC2.z_,faceD2.z_});
                    
                    contact1 = Vector3D(std::max(minX1,minX2),0.5f*(faceA1.y_+faceA2.y_),std::max(minZ1,minZ2));
                    contact2 = Vector3D(std::max(minX1,minX2),0.5f*(faceA1.y_+faceA2.y_),std::min(maxZ1,maxZ2));
                    contact3 = Vector3D(std::min(maxX1,maxX2),0.5f*(faceA1.y_+faceA2.y_),std::min(maxZ1,maxZ2));
                    contact4 = Vector3D(std::min(maxX1,maxX2),0.5f*(faceA1.y_+faceA2.y_),std::max(minZ1,minZ2));
                }
                else if(minPenetrationIndex==2) //z face of cuboid1
                {
                    if(negativeNormal)
                    {
                        faceA1.z_*=-1.0f; faceC1.z_*=-1.0f; faceB1.y_*=-1.0f;faceC1.y_*=-1.0f;
                    }
                    else
                    {
                        faceB1.z_*=-1.0f; faceD1.z_*=-1.0f; faceC1.y_*=-1.0f;faceD1.y_*=-1.0f;
                    }
                    
                    std::cout << "Cuboid 1 face (own coords): " << faceA1 << faceB1 << faceC1 << faceD1 << std::endl;
                    
                    //clamp faces to each other
                    
                    auto minY1 = std::min({faceA1.y_,faceB1.y_,faceC1.y_,faceD1.y_});
                    auto minX1 = std::min({faceA1.x_,faceB1.x_,faceC1.x_,faceD1.x_});
                    auto maxY1 = std::max({faceA1.y_,faceB1.y_,faceC1.y_,faceD1.y_});
                    auto maxX1 = std::max({faceA1.x_,faceB1.x_,faceC1.x_,faceD1.x_});
                    
                    auto minY2 = std::min({faceA2.y_,faceB2.y_,faceC2.y_,faceD2.y_});
                    auto minX2 = std::min({faceA2.x_,faceB2.x_,faceC2.x_,faceD2.x_});
                    auto maxY2 = std::max({faceA2.y_,faceB2.y_,faceC2.y_,faceD2.y_});
                    auto maxX2 = std::max({faceA2.x_,faceB2.x_,faceC2.x_,faceD2.x_});
                    
                    contact1 = Vector3D(std::max(minX1,minX2),std::max(minY1,minY2),0.5f*(faceA1.z_+faceA2.z_));
                    contact2 = Vector3D(std::max(minX1,minX2),std::min(maxY1,maxY2),0.5f*(faceA1.z_+faceA2.z_));
                    contact3 = Vector3D(std::min(maxX1,maxX2),std::min(maxY1,maxY2),0.5f*(faceA1.z_+faceA2.z_));
                    contact4 = Vector3D(std::min(maxX1,maxX2),std::max(minY1,minY2),0.5f*(faceA1.z_+faceA2.z_));
                }
                
                std::cout << "Clamped contacts (cuboid1 coords)" << contact1 << contact2 << contact3 << contact4 << std::endl;
                
                //now convert to world coords
                
                contact1 = contact1 * R1 + cuboid1.p;
                contact2 = contact2 * R1 + cuboid1.p;
                contact3 = contact3 * R1 + cuboid1.p;
                contact4 = contact4 * R1 + cuboid1.p;
                
                Contact contactA;
                contactA.worldLocation = contact1;
                contactA.worldNormal = (minPenetrationNormal * R1) * -1.0f; //reverse to align with convention in contact solver
                contactA.penetrationDepth = minPenetration;
                Contact contactB;
                contactB.worldLocation = contact2;
                contactB.worldNormal = (minPenetrationNormal * R1) * -1.0f; //reverse to align with convention in contact solver
                contactB.penetrationDepth = minPenetration;
                Contact contactC;
                contactC.worldLocation = contact3;
                contactC.worldNormal = (minPenetrationNormal * R1) * -1.0f; //reverse to align with convention in contact solver
                contactC.penetrationDepth = minPenetration;
                Contact contactD;
                contactD.worldLocation = contact4;
                contactD.worldNormal = (minPenetrationNormal * R1) * -1.0f; //reverse to align with convention in contact solver
                contactD.penetrationDepth = minPenetration;
                
                std::cout << "Contacts (world coords)" << contactA.worldLocation << contactB.worldLocation << contactC.worldLocation << contactD.worldLocation << std::endl;
                
                contacts.push_back(contactA);
                contacts.push_back(contactB);
                contacts.push_back(contactC);
                contacts.push_back(contactD);
                
            }
        }
    
    
    
    
    }
    
    return contacts;
}



ContactManifold Cuboid::clipSutherlandHodgman(const Face& refFace, const Face& incFace, Vector3D refOutwardNormal, Vector3D incOutwardNormal, Matrix3x3 refWorld, Vector3D refPos)
{
    ContactManifold manifold;
    std::cout << "Sutherland Hodgson" << std::endl;
    refFace.print("RefFace");
    incFace.print("IncFace");
    refOutwardNormal.print("RefNormal");
    incOutwardNormal.print("IncNormal");
    
    //construct planes from edges of reference face and initialise clipped vertex vector
    
    std::vector<Vector3D> clippedVertices;
    std::vector<Vector3D> clippedVerticesNew;
    std::array<Plane,4> refEdgePlanes;
    
    for(int i = 0; i < 4; i++)
    {
        clippedVertices.push_back(incFace.vx[i]);
        refEdgePlanes[i].point = refFace.vx[i];
        auto& nextPoint = i < 3 ? refFace.vx[i+1] : refFace.vx[0];
        refEdgePlanes[i].normal = Vector3D::cross(refFace.vx[i] - nextPoint, refOutwardNormal).getNormalized();
        refEdgePlanes[i].normal.print("Normal " + std::to_string(i));
    }
            
    //iterate over the edges of the reference face
    for(auto& plane: refEdgePlanes)
    {
        clippedVertices.push_back(clippedVertices[0]); //just to make the final point have somewhere to go
        clippedVerticesNew.clear();
        std::cout << "new plane" << std::endl;
        std::cout << plane.point << std::endl;
        
        //iterate over the clipped vertex list
        for(int i = 0; i + 1 < clippedVertices.size(); i++)
        {
            auto& currentPoint = clippedVertices[i];
            auto& nextPoint = clippedVertices[i];

            auto p1In = plane.pointIsBelow(currentPoint);
            auto p2In = plane.pointIsBelow(nextPoint);
            
            currentPoint.print("Current point");
            nextPoint.print("Next point");
            std::cout << p1In << ":" << p2In << std::endl;
            
            //calculate intersection
            auto d = (nextPoint-currentPoint).getNormalized();
            auto denominator = Vector3D::dot(d,plane.normal);
            Vector3D intersection{};
            
            if(denominator > 1e-8)
            {
                double t = Vector3D::dot(plane.point - currentPoint,plane.normal) / denominator;
                intersection = currentPoint + d * t;
            }
            
            if(p1In && p2In)clippedVerticesNew.push_back(nextPoint);
            if(p1In && !p2In)clippedVerticesNew.push_back(intersection);
            if(!p1In && p2In){clippedVerticesNew.push_back(intersection);clippedVerticesNew.push_back(nextPoint);}
        }

        clippedVertices = clippedVerticesNew;
    }

    double maxPenetration{};
    
    for(auto vertex: clippedVertices)
    {
        vertex.print("Clipped vertex: ");
        auto penetration = Vector3D::dot(refFace.vx[0],refOutwardNormal) - Vector3D::dot(vertex,refOutwardNormal);
        if(penetration>maxPenetration)maxPenetration=penetration;
        std::cout << penetration << std::endl;
    }

    for(auto vertex: clippedVertices)
    {
        auto penetration = Vector3D::dot(refFace.vx[0],refOutwardNormal) - Vector3D::dot(vertex,refOutwardNormal);
        if(penetration==maxPenetration)
        {
            Contact contact;
            contact.worldNormal = refOutwardNormal * refWorld;
            contact.worldLocation = vertex + (refOutwardNormal * penetration * 0.5f);
            manifold.contacts.push_back(contact);
        }
    }

    return manifold;
}
