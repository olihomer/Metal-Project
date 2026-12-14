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
    
    for(int substep = 0; substep < 5; substep++)
    {
        integrateVelocities(world, dt/5);
        
        auto contactManifolds = detectCollisions(world);
        
        warmStartContacts(contactManifolds);
        solveContactsIterator(world, contactManifolds, dt/5, 8);
        cacheContacts(contactManifolds);
        
        integratePositions(world, dt/5);
    }
    
    for(int i=0; i<3; i++)
    {
        auto contactManifolds = detectCollisions(world);
        if(contactManifolds.size()==0)break;
        correctPenetrations(world, contactManifolds);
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
    int iterations = 5;
    
    for(int iteration = 0; iteration < iterations; iteration++)
        for(auto& contactManifold: contactManifolds)
            for(auto & contact: contactManifold.contacts)
            {
                auto* rb1 = contact.entity1.rigidbody;
                auto* rb2 = contact.entity2.rigidbody;
                auto* trans1 = contact.entity1.transform;
                auto* trans2 = contact.entity2.transform;
                
                //auto r1 = contact.worldLocation - trans1->position_; //vector from centre of mass to contact point
                //auto r2 = contact.worldLocation - trans2->position_;
       
                //recalculate penetration
                
                auto R1 = trans1->rotation_.toMatrix3x3();
                auto R2 = trans2->rotation_.toMatrix3x3();

                auto r1 = contact.surface1 * R1;
                auto r2 = contact.surface2 * R2;

                auto p1 = trans1->position_ + r1;
                auto p2 = trans2->position_ + r2;

                contact.penetrationDepth = Vector3Dd::dot(
                    p2 - p1, contact.worldNormal
                );
                
                
                if(showDebug) std::cout << "Penetration to correct: " << contact.penetrationDepth << " along normal " << contact.worldNormal << std::endl;
                if(contact.penetrationDepth<=0.0)continue;
       
                
                
                if(showDebug){
                    trans1->position_.print("Position 1 before");
                    trans2->position_.print("Position 2 before");
                    std::cout << "Delta mag before " << (trans2->position_-trans1->position_).magnitude() << std::endl;
                }
                
                auto adjustedPenetration = correctionFactor * std::max(0.0, contact.penetrationDepth - slop);
                
                auto r1Xn = Vector3Dd::cross(r1, contact.worldNormal);
                auto r2Xn = Vector3Dd::cross(r2, contact.worldNormal);
                
                auto K = rb1->invMass + rb2->invMass
                + Vector3Dd::dot(r1Xn, rb1->inverseWorldInertia * r1Xn)
                + Vector3Dd::dot(r2Xn, rb2->inverseWorldInertia * r2Xn);
                
                double lambda = adjustedPenetration / K;
                
                auto dx1 = contact.worldNormal * (lambda * rb1->invMass);
                auto dx2 = contact.worldNormal * (-lambda * rb2->invMass);
                
                auto dTheta1 = (r1Xn * rb1->inverseWorldInertia) * lambda;
                auto dTheta2 = (r2Xn * rb2->inverseWorldInertia) * -lambda;
                
                Quaternion q1,q2;
                q1.setRotationAroundAxis(dTheta1.magnitude(), dTheta1.getNormalized());
                q2.setRotationAroundAxis(dTheta2.magnitude(), dTheta2.getNormalized());
                
                auto delta = trans2->position_ - trans1->position_;
                auto check = Vector3D::dot(contact.worldNormal,delta);
                //if(check>0)throw std::runtime_error("reverse correction");
                
                if(dx1.magnitude()>1.0f || dx2.magnitude()>1.0f)throw std::runtime_error("runaway correction");
                
                trans1->position_ = trans1->position_ + dx1 * (1/(float)iterations);
                trans2->position_ = trans2->position_ + dx2 * (1/(float)iterations);
                
                trans1->rotation_ = q1 * trans1->rotation_;
                trans2->rotation_ = q2 * trans2->rotation_;
                
                trans1->rotation_.normalise();
                trans2->rotation_.normalise();
            
                //recompute inertia
                rb1->updateWorldInertia(trans1->rotation_);
                rb2->updateWorldInertia(trans2->rotation_);

                rb1->angularVelocity = rb1->angularMomentum * rb1->inverseWorldInertia;
                rb2->angularVelocity = rb2->angularMomentum * rb2->inverseWorldInertia;
                
                
                if(showDebug){
                    dx1.print("Correction 1");
                    dx2.print("Correction 2");
                    trans1->position_.print("Position 1 after");
                    trans2->position_.print("Position 2 after");
                    std::cout << "Delta mag after " << (trans2->position_-trans1->position_).magnitude() << std::endl;
                }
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
                    contact.penetrationDepth = sumColliders - separationVector.magnitude();
                    contact.worldNormal = separationVector.getNormalized();
                    
                    //store the target normal separation velocity
                    double vn = Vector3D::dot(candidate2.rigidbody->velocity-candidate1.rigidbody->velocity,contact.worldNormal);
                    double e = 0.5 * (candidate1.rigidbody->elasticity + candidate2.rigidbody->elasticity);
                    contact.targetNormalVelocity = vn > bounceThreshold ? -e * vn: 0.0;

                    contact.worldLocation = candidate2.transform->position_ + (contact.worldNormal * candidate2.rigidbody->collider_.r_);
                    contact.localLocation1 = (contact.worldLocation - candidate1.transform->position_) * candidate1.transform->rotation_.toMatrix3x3().transpose();
                    contact.localLocation2 = (contact.worldLocation - candidate2.transform->position_) * candidate2.transform->rotation_.toMatrix3x3().transpose();
                    contact.surface1 = contact.localLocation1;
                    contact.surface2 = contact.localLocation2;
                    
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
                    contact.penetrationDepth = -separation; //penetration depth is a positive number (or zero for no penetration)
                    contact.worldNormal = Vector3D(0,-1,0);
                    
                    //store the target normal separation velocity
                    double vn = Vector3D::dot(sphere.rigidbody->velocity,contact.worldNormal);
                    double e = 0.5 * (sphere.rigidbody->elasticity + ground.rigidbody->elasticity);
                    contact.targetNormalVelocity = vn > bounceThreshold ? -e * vn: 0.0;

                    contact.worldLocation = Vector3D(sphere.transform->position_.x_,ground.transform->position_.y_,sphere.transform->position_.z_);
                    contact.localLocation1 = contact.worldLocation;
                    contact.localLocation2 = (contact.worldLocation - sphere.transform->position_) * sphere.transform->rotation_.toMatrix3x3().transpose();
                    contact.surface1 = contact.localLocation1;
                    contact.surface2 = contact.localLocation2;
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
                            contact.localLocation1 = contact.worldLocation - ground.transform->position_;
                            contact.surface1 = contact.localLocation1;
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
                
                if(distanceSquared==0) // sphere is inside the cuboid
                {
                    auto facex = sphereCenterCuboidCoords.x_ < 0.0f ? -halfEdge.x_ : halfEdge.x_;
                    auto facey = sphereCenterCuboidCoords.y_ < 0.0f ? -halfEdge.y_ : halfEdge.y_;
                    auto facez = sphereCenterCuboidCoords.z_ < 0.0f ? -halfEdge.z_ : halfEdge.z_;
                    closestPointCuboidCoords = Vector3D(facex,facey,facez);
                    delta = sphereCenterCuboidCoords - closestPointCuboidCoords;
                    distanceSquared = Vector3D::dot(delta,delta);
                }
                
                double maxDistance = sphere.rigidbody->collider_.r_ + collisionThreshold;
                if(distanceSquared < (maxDistance*maxDistance))
                {
                    //cuboid and sphere are colliding
                    double distance = std::sqrt(distanceSquared);
                    auto normal = delta * (1/distance);
                    double penetration = sphere.rigidbody->collider_.r_ - distance;
                    
                    //populate contact manifold
                    
                    ContactManifold contactManifold;
                    Contact contact;
                    contact.entity1 = sphere;
                    contact.entity2 = cuboid;
                    contact.penetrationDepth = penetration; //penetration depth is a positive number
                    contact.worldNormal = normal * cuboid.transform->rotation_.toMatrix3x3();
                    contact.worldLocation = closestPointCuboidCoords * cuboid.transform->rotation_.toMatrix3x3() + cuboid.transform->position_;
                    contact.localLocation1 = (contact.worldLocation - sphere.transform->position_) * sphere.transform->rotation_.toMatrix3x3().transpose();
                    contact.localLocation2 = closestPointCuboidCoords;
                    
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


            
            //get relative velocity (translational + angular) of the two contact points
            
            auto r1 = contact.worldLocation - contact.entity1.transform->position_; //vector from centre of mass to contact point
            auto r2 = contact.worldLocation - contact.entity2.transform->position_;
            
            auto vContact1 = Vector3Dd(rb1->velocity) + Vector3Dd::cross(rb1->angularVelocity,r1); //velocity at contact point
            auto vContact2 = Vector3Dd(rb2->velocity) + Vector3Dd::cross(rb2->angularVelocity,r2);

            auto vRel = vContact2 - vContact1; //relative velocity at contact point
            
            //normal impulse => angular and linear
                        
            double relativeNormalSpeed = Vector3Dd::dot(vRel,contact.worldNormal); // +ve means converging
            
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
            
            double targetVn = contact.targetNormalVelocity;
            if(contact.penetrationDepth < 0.0)
            {
                targetVn = -contact.penetrationDepth / dt;
            }
            
            auto deltaJn = ((relativeNormalSpeed - targetVn) * effectiveMass); //normal impulse
            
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
            
            auto torque1 = Vector3Dd::cross(Jn*-1.0f,r1); //update torques from normal linear impulse and radius
            auto torque2 = Vector3Dd::cross(Jn*-1.0f,r2);
            
            rb1->angularMomentum = rb1->angularMomentum + torque1; //apply torques to angular momentum
            rb2->angularMomentum = rb2->angularMomentum - torque2;
            
            rb1->angularVelocity = rb1->angularMomentum * rb1->inverseWorldInertia; //apply angular momentum to angular velocity
            rb2->angularVelocity = rb2->angularMomentum * rb2->inverseWorldInertia;

            //RB1 AND RB2 VELOCITY + ANGULAR VELOCITY HAVE BEEN UPDATED SO RECALCULATE vREL
            
            vContact1 = Vector3Dd(rb1->velocity) + Vector3Dd::cross(rb1->angularVelocity,r1); //velocity at contact point
            vContact2 = Vector3Dd(rb2->velocity) + Vector3Dd::cross(rb2->angularVelocity,r2);

            vRel = vContact2 - vContact1; //relative velocity at contact point
            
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
            
            torque1 = Vector3Dd::cross(Jt,r1); //update torques from tangential linear impulse and radius
            torque2 = Vector3Dd::cross(Jt,r2);
            
            rb1->angularMomentum = rb1->angularMomentum + torque1; //apply torques to angular momentum
            rb2->angularMomentum = rb2->angularMomentum - torque2;
            
            rb1->angularVelocity = rb1->angularMomentum * rb1->inverseWorldInertia; //apply angular momentum to angular velocity
            rb2->angularVelocity = rb2->angularMomentum * rb2->inverseWorldInertia;

            //RB1 AND RB2 VELOCITY + ANGULAR VELOCITY HAVE BEEN UPDATED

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
            
            rb1->angularMomentum = rb1->angularMomentum - spinImpulse - rollingImpulse; //apply angular impulses to angular momentum
            rb2->angularMomentum = rb2->angularMomentum + spinImpulse + rollingImpulse;
            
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
        
        if(iMax2+collisionThreshold<iMin1 || iMin2>iMax1+collisionThreshold){
            if(showDebug){std::cout << "Normal index " << i << std::endl;
                std::cout<<"Separation = " << std::max(iMin1-iMax2,iMin2-iMax1) << std::endl;}
            colliding = false;
        }
        else
        {
            float penetration = std::min(iMax1-iMin2,iMax2-iMin1);
            if(penetration < (minPenetration - ((minPenetrationIndex<6 && i>5)?faceBias:0.0f)))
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

        if(showDebug){
            std::cout << "\nMinimum penetration = " << minPenetration << " at normal " << minPenetrationNormal << " (index = " << minPenetrationIndex << ")" << std::endl;
            std::cout << "Normal corresponds to " << descriptions[minPenetrationIndex] << std::endl;
            std::cout << "Normal in cuboid 2 coordinates = " << minPenetrationNormal2 << std::endl;
        }
        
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

            if(showDebug)std::cout << "Cuboid 1 edge = " << va1 << " to " << vb1 << std::endl;
            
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
            if(showDebug)std::cout << "Cuboid 2 edge = " << va2 << " to " << vb2 << std::endl;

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
            if(showDebug)std::cout << "Determinant" << solver.getDeterminant() << std::endl;
            auto inverse = solver.getInverse();
            auto solution = constants * inverse;
            
            auto clampedX = std::clamp(solution.x_,0.0f,(vb1-va1).magnitude());
            if(clampedX!=solution.x_)solution.y_ = Vector3D::dot(d,n2) + n1n2 * clampedX;
            auto clampedY = std::clamp(solution.y_,0.0f,(vb2-va2).magnitude());
            if(clampedY!=solution.y_)solution.x_ = clampedY * n1n2 - Vector3D::dot(d,n1);
            clampedX = std::clamp(solution.x_,0.0f,(vb1-va1).magnitude());

            Vector3D solution1 = (n1 * clampedX) + va1; // cuboid1 collision point in local coords
            Vector3D solution2 = (n2 * clampedY) + p1p2inR1 + va2*R2inR1; //cuboid2 collision point in cuboid1 local coords
            
            Vector3D surface1 = solution1;
            Vector3D surface2 = (n2 * clampedY) + va2;
            
            if(showDebug)std::cout << "Cuboid 1 local coords - Solution 1: " << solution1 << " Solution 2: " << solution2 << std::endl;
            
            auto solution1World = cuboid1.p + solution1 * R1;
            auto solution2World = cuboid1.p + solution2 * R1;
            auto midSolutionWorld = (solution1World + solution2World) * 0.5f;
            
            if(showDebug)std::cout << "World coords - Solution 1: " << solution1World << " Solution 2: " << solution2World << " Average: " << midSolutionWorld << std::endl;
            
            Contact contact;
            contact.worldLocation = midSolutionWorld;
            contact.localLocation1 =
                (contact.worldLocation - cuboid1.p)
                * R1.transpose();
            
            contact.localLocation2 =
                (contact.worldLocation - cuboid2.p)
                * R2.transpose();
            contact.worldNormal = (minPenetrationNormal * R1) * -1.0f; //reverse to align with convention in contact solver
            contact.penetrationDepth = minPenetration;
            contact.surface1 = surface1;
            contact.surface2 = surface2;
            contacts.push_back(contact);
            
            
        }
        else //FACE CONTACT. prepare reference + incidence faces and send to Sutherland-Hodgeman to derive contacts
        {
            auto normal2 = (minPenetrationNormal * R1inR2) * -1.0f; //normal in cuboid 2 coords
            
            // determine reference cuboid and incident cuboid
            // everything happens in coord system of reference cuboid
            
            const bool refIsCuboid1 = minPenetrationIndex < 3;
            
            auto& referenceCuboid = refIsCuboid1 ? cuboid1 : cuboid2;
            auto& incidentCuboid = refIsCuboid1 ? cuboid2 : cuboid1;
            auto referenceOutwardsNormal = refIsCuboid1 ? minPenetrationNormal : normal2; //make sure we have normal in the right coordinate system
            auto translatedRefNormal = refIsCuboid1 ? normal2 : minPenetrationNormal;
            auto coordRotation = refIsCuboid1 ? R2inR1 : R1inR2;
            auto coordTranslation = refIsCuboid1 ? p1p2inR1 : (p1p2inR2 * -1.0f);
            auto refWorld = refIsCuboid1 ? R1 : R2;
            auto refPosition = refIsCuboid1 ? cuboid1.p : cuboid2.p;
            auto worldtoIncTrans = refIsCuboid1 ? cuboid2.p : cuboid1.p;
            auto worldtoIncRot = refIsCuboid1 ? R2.transpose() : R1.transpose();
            
            //construct reference face
            
            auto refFaceMax = referenceCuboid.halfEdge;
            auto refFaceMin = refFaceMax * -1.0f;
            Face refFace;
            
            if(minPenetrationIndex==0 || minPenetrationIndex==3) //x face
            {
                if(referenceOutwardsNormal.x_<0)refFaceMax.x_*=-1.0f;
                else refFaceMin.x_*=-1.0f;
                refFace.vx[0] = Vector3D(refFaceMin.x_,refFaceMin.y_,refFaceMin.z_);
                refFace.vx[1] = Vector3D(refFaceMin.x_,refFaceMax.y_,refFaceMin.z_);
                refFace.vx[2] = Vector3D(refFaceMin.x_,refFaceMax.y_,refFaceMax.z_);
                refFace.vx[3] = Vector3D(refFaceMin.x_,refFaceMin.y_,refFaceMax.z_);
            }
            else if(minPenetrationIndex==1 || minPenetrationIndex==4) //y face
            {
                if(referenceOutwardsNormal.y_<0)refFaceMax.y_*=-1.0f;
                else refFaceMin.y_*=-1.0f;
                refFace.vx[0] = Vector3D(refFaceMin.x_,refFaceMin.y_,refFaceMin.z_);
                refFace.vx[1] = Vector3D(refFaceMax.x_,refFaceMin.y_,refFaceMin.z_);
                refFace.vx[2] = Vector3D(refFaceMax.x_,refFaceMin.y_,refFaceMax.z_);
                refFace.vx[3] = Vector3D(refFaceMin.x_,refFaceMin.y_,refFaceMax.z_);
            }
            else //z face
            {
                if(referenceOutwardsNormal.z_<0)refFaceMax.z_*=-1.0f;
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
            
            contacts = clipSutherlandHodgman(refFace, incFace, referenceOutwardsNormal, incidentOutwardsNormal * coordRotation, refWorld, refPosition);
            for(auto& contact: contacts)
            {
                contact.worldNormal = minPenetrationNormal * R1 * -1.0f;
                contact.localLocation1 =
                    (contact.worldLocation - cuboid1.p)
                    * R1.transpose();

                contact.localLocation2 =
                    (contact.worldLocation - cuboid2.p)
                    * R2.transpose();
                
                contact.surface2 = (contact.surface2 -  cuboid2.p) * R2.transpose();
            }
        }
    
    }
    
    return contacts;
}



std::vector<Contact> Cuboid::clipSutherlandHodgman(const Face& refFace, const Face& incFace, Vector3D refOutwardNormal, Vector3D incOutwardNormal, Matrix3x3 refWorld, Vector3D refPos)
{
    std::vector<Contact> contacts;
    
    //construct planes from edges of reference face and initialise clipped vertex vector
    
    std::vector<Vector3D> clippedVertices;
    std::vector<Vector3D> clippedVerticesNew;
    std::array<Plane,4> refEdgePlanes;
    
    auto centre = (refFace.vx[0] + refFace.vx[2]) * 0.5f;
    
    for(int i = 0; i < 4; i++)
    {
        clippedVertices.push_back(incFace.vx[i]);
        refEdgePlanes[i].point = refFace.vx[i];
        auto& nextPoint = i < 3 ? refFace.vx[i+1] : refFace.vx[0];
        refEdgePlanes[i].normal = Vector3D::cross(refFace.vx[i] - nextPoint, refOutwardNormal).getNormalized();
        if(showDebug)refEdgePlanes[i].normal.print("Normal " + std::to_string(i));
        
        //make sure normals face outwards
        if (Vector3D::dot(
                centre - refEdgePlanes[i].point,
                refEdgePlanes[i].normal) > 0)
        {
            refEdgePlanes[i].normal =
                refEdgePlanes[i].normal * -1.0f;
        }
    }
            
    //iterate over the edges of the reference face
    for(auto& plane: refEdgePlanes)
    {
        if(clippedVertices.size()>0)clippedVertices.push_back(clippedVertices[0]); //just to make the final point have somewhere to go
        clippedVerticesNew.clear();
        
        //iterate over the clipped vertex list
        for(int i = 0; i + 1 < clippedVertices.size(); i++)
        {
            auto& currentPoint = clippedVertices[i];
            auto& nextPoint = clippedVertices[i+1];

            auto p1In = plane.pointIsBelow(currentPoint);
            auto p2In = plane.pointIsBelow(nextPoint);
                        
            Vector3D intersection{};
            
            if(p1In!=p2In) // line crosses the plane: calculate intersection
            {
                auto d = (nextPoint-currentPoint);
                auto denominator = Vector3D::dot(d,plane.normal);
                
                if(std::abs(denominator) > 1e-8)
                {
                    double t = Vector3D::dot(plane.point - currentPoint,plane.normal) / denominator;
                    intersection = currentPoint + d * t;
                }
                else
                {
                    intersection = p1In?currentPoint:nextPoint;
                    p1In = true;
                    p2In = false;
                }
            }
            
            if(p1In && p2In)clippedVerticesNew.push_back(nextPoint);
                else if (p1In && !p2In)clippedVerticesNew.push_back(intersection);
                else if(!p1In && p2In){clippedVerticesNew.push_back(intersection);clippedVerticesNew.push_back(nextPoint);}
        }

        clippedVertices = clippedVerticesNew;
    }

    for(auto vertex: clippedVertices)
    {
        auto penetration = Vector3D::dot(refFace.vx[0],refOutwardNormal) - Vector3D::dot(vertex,refOutwardNormal);
        int i = 0;
        if(penetration>=-collisionThreshold)
        {
            Contact contact;
            contact.worldLocation = (vertex + (refOutwardNormal * penetration * 0.5f)) * refWorld + refPos;
            contact.surface1 = refFace.vx[i++];
            contact.surface2 = vertex * refWorld + refPos; //note - this is in world space
            contact.penetrationDepth = penetration;
            contacts.push_back(contact);
        }
    }

    return contacts;
}


void PhysicsSystem::cacheContacts(const std::vector<ContactManifold>& manifolds)
{
    contactCache_.clear();
    
    for(auto& manifold:manifolds) //each individual manifold represents a collision between two entities
    {
        if(!manifold.contacts.size())continue;
        auto id1 = manifold.contacts[0].entity1.entity.slotIndex;
        auto id2 = manifold.contacts[0].entity2.entity.slotIndex;
        auto idPair = makePairID(id1,id2);
        
        contactCache_[idPair] = manifold;
    }
}


void PhysicsSystem::warmStartContacts(std::vector<ContactManifold>& manifolds)
{
    
    for(auto& manifold: manifolds)
        for(auto& contact: manifold.contacts)
        {
            auto it = contactCache_.find(makePairID(contact.entity1.entity.slotIndex, contact.entity2.entity.slotIndex));
            if(it!=contactCache_.end())
            {
                auto& warmContactManifold = it->second;
                for(auto& warmContact: warmContactManifold.contacts)
                {
                    if((warmContact.entity1.entity==contact.entity1.entity && (warmContact.localLocation1 - contact.localLocation1).magnitude() < matchingThreshold && (warmContact.localLocation2 - contact.localLocation2).magnitude() < matchingThreshold))
                    {
                        RigidBody *rb1,*rb2;
                        Vector3D r1,r2;
                        
                        //check worldnormal
                        if(Vector3D::dot(warmContact.worldNormal,contact.worldNormal) < 0.95f)continue;
                        
                        if(warmContact.entity1.entity==contact.entity1.entity){rb1 = contact.entity1.rigidbody; rb2 = contact.entity2.rigidbody;r1 = contact.worldLocation - contact.entity1.transform->position_;r2 = contact.worldLocation - contact.entity2.transform->position_;}
                        if(warmContact.entity1.entity==contact.entity2.entity){rb1 = contact.entity2.rigidbody; rb2 = contact.entity1.rigidbody;r1 = contact.worldLocation - contact.entity2.transform->position_;r2 = contact.worldLocation - contact.entity1.transform->position_;}

                        if(showDebug)std::cout << "Matched warm contact!" << std::endl;
                        contact.impulseAccumulator = warmContact.impulseAccumulator;
                        
                        auto Jn = contact.worldNormal * contact.impulseAccumulator.normalLinear;
                        
                        auto& Jt = contact.impulseAccumulator.tangentialLinear;
                        auto n = contact.worldNormal;

                        Jt = Jt - n * Vector3Dd::dot(Jt, n);

                        auto J = Jn - Jt;

                        rb1->velocity += J * rb1->invMass;
                        rb2->velocity += J * -rb2->invMass;
                    
                        auto spinImpulse =
                            contact.worldNormal * contact.impulseAccumulator.spinAngular;

                        auto rollingImpulse =  contact.impulseAccumulator.rollAngular;
                        
                        rb1->angularMomentum +=
                            Vector3Dd::cross(r1, J)
                            - spinImpulse - rollingImpulse;

                        rb2->angularMomentum = rb2->angularMomentum -
                            (Vector3Dd::cross(r2, J)
                            - spinImpulse - rollingImpulse);
                        
                        rb1->angularVelocity = rb1->angularMomentum * rb1->inverseWorldInertia; //apply angular momentum to angular velocity
                        rb2->angularVelocity = rb2->angularMomentum * rb2->inverseWorldInertia;
                        
                        warmContact.localLocation1 = Vector3D(MAXFLOAT,MAXFLOAT,MAXFLOAT); //stop these being used again
                        warmContact.localLocation2 = Vector3D(MAXFLOAT,MAXFLOAT,MAXFLOAT);
                        
                    }
                    
                }
            }
        }
    
}

