//
//  PhysicsSystem.hpp
//  Metal Project
//
//  Created by Oliver Homer on 29/10/2026.
//

#ifndef PhysicsSystem_hpp
#define PhysicsSystem_hpp

#include "World.hpp"
#include <vector>
#include <unordered_map>

constexpr float touchingDistance = 0.0001f;
constexpr float collisionThreshold = 0.01f;
constexpr float bounceThreshold = 0.5f;
constexpr std::string_view faceNames[6] = {"Left","Right","Bottom","Top","Backwards","Forwards"};

struct CollisionCandidate
{
    ECS::Handle<ECS::Entity> entity;
    RigidBody* rigidbody;
    Transform* transform;
};

struct ImpulseAccumulator
{
    double normalLinear{};
    Vector3Dd tangentialLinear{};
    double spinAngular{};
    Vector3Dd rollAngular{};
};

struct Contact
{
    CollisionCandidate entity1{};
    CollisionCandidate entity2{};
    Vector3D worldLocation{};
    Vector3D localLocation1{};
    Vector3D localLocation2{};
    Vector3D surface1{};
    Vector3D surface2{};
    Vector3D worldNormal{};
    ImpulseAccumulator impulseAccumulator{};
    double penetrationDepth{};
    bool isRolling = false;
    double targetNormalVelocity{};
    
};

struct IndexedContacts
{
    
};

struct ContactManifold
{
    std::vector<Contact> contacts;
    
    Contact& deepestContact()
    {
        if(contacts.empty())throw std::runtime_error("Empty contact manifold");
        Contact* deepest = &contacts.front();

        for(auto& contact: contacts)
                if(contact.penetrationDepth>deepest->penetrationDepth)deepest=&contact;
                
        return *deepest;
    }
};


struct ForceAccumulator
{
    Vector3D netForce{};
    Vector3Dd netTorque{};
};

struct Face
{
    std::array<Vector3D,4> vx;
    Face() = default;
    Face(Vector3D v1, Vector3D v2, Vector3D v3, Vector3D v4){vx[0]=v1;vx[1]=v2;vx[2]=v3;vx[3]=v4;}
    Face operator*(const Matrix3x3& mat){return Face(vx[0]*mat,vx[1]*mat,vx[2]*mat,vx[3]*mat);}
    Face operator+(const Vector3D& v){return Face(vx[0]+v,vx[1]+v,vx[2]+v,vx[3]+v);}
    void print(std::string comment) const{vx[0].print(comment+" p0");vx[1].print(comment+" p1");vx[2].print(comment+" p2");vx[3].print(comment+" p3");}
};

struct Plane
{
    Plane(Vector3D p=Vector3D(0,0,0), Vector3D n=Vector3D(0,0,0)){point = p; normal = n.getNormalized();}
    Vector3D point{};
    Vector3D normal{};
    bool pointIsAbove(Vector3D x){return(Vector3D::dot(x-point,normal)>0);}
    bool pointIsBelow(Vector3D x){return(Vector3D::dot(x-point,normal)<=0);}
    bool pointOnPlane(Vector3D x){return(Vector3D::dot(x-point,normal)==0);}
};

struct Cuboid
{
    Cuboid(Vector3D point_, Vector3D halfEdge_, Quaternion rotation_):p(point_),halfEdge(halfEdge_),rotation(rotation_){}
    Vector3D p{};
    Vector3D halfEdge{};
    Quaternion rotation{};
    std::vector<Contact> isColliding(Cuboid& cuboid2);
    std::vector<Contact> clipSutherlandHodgman(const Face& refFace, const Face& incFace, Vector3D refOutwardNormal, Vector3D incOutwardNormal, Matrix3x3 refWorld, Vector3D refPos);
    static constexpr float faceBias = 0.02f; //edges need to be penetrating by more than this to override a face contact

};

class PhysicsSystem
{
public:
    void updatePhysics(World& world, double dt);
    
    double timeElapsed{};
    double magT0{};
    double magT1{};
private:
    static constexpr float gravity = 1.0f * 9.81f;
    static constexpr float density = 1.225f;
    static constexpr float minVelocity = 0.005f;
    static constexpr float stickingThreshold = 0.05f;
    static constexpr float zeroRestitutionThreshold = 0.005f;
    static constexpr double slop = 0.001; // threshold for penetration correction
    static constexpr double correctionFactor = 0.3;
    static constexpr float matchingThreshold = 0.01f; //threshold for matching contacts
    
    std::unordered_map<uint64_t, ContactManifold> contactCache_;
    
    void resolveCollisions(Transform& transform, RigidBody& rigidbody) const;
    ForceAccumulator accumulateForces(const Transform& transform, RigidBody& rigidbody, double dt) const;
    void integrateVelocities(World& world, double dt);
    void integratePositions(World& world, double dt);
    void integrateEntityVelocities(Transform& transform, RigidBody& rigidbody, double dt);
    void integrateEntityPositions(Transform& transform, RigidBody& rigidbody, double dt);
    std::vector<ContactManifold> detectCollisions(World& world);
    void solveContactsIterator(World& world, std::vector<ContactManifold>& contacts, double dt, int iterations);
    void correctPenetrations(World& world, std::vector<ContactManifold>& contacts) const;
    void cacheContacts(const std::vector<ContactManifold>& manifolds);
    void applyDamping(RigidBody& rigidbody) const;
    void warmStartContacts(std::vector<ContactManifold>& manifolds);
    
    std::uint64_t makePairID(std::uint32_t a, std::uint32_t b) const
    {
        if(a>b)std::swap(a,b);
        return (static_cast<std::uint64_t>(a) << 32) | b;
    }
    
};



#endif /* PhysicsSystem_hpp */
