// ============================================================================
//  BulletWrapper.cpp  –  Bullet 2 API (klassiek + MultiBody)  –  cdecl/x64
// ============================================================================

#include <btBulletDynamicsCommon.h>
#include <BulletCollision/CollisionDispatch/btCollisionDispatcher.h>
#include <LinearMath/btScalar.h>
#include <BulletCollision/CollisionShapes/btBoxShape.h>
#include <BulletCollision/CollisionShapes/btStaticPlaneShape.h>
#include <LinearMath/btDefaultMotionState.h>
#include <LinearMath/btQuaternion.h>
#include <LinearMath/btTransform.h>
#include <LinearMath/btVector3.h>

#include <BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h>
#include <BulletDynamics/Featherstone/btMultiBody.h>
#include <BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h>
#include <BulletDynamics/Featherstone/btMultiBodyJointMotor.h>
#include <BulletDynamics/Featherstone/btMultiBodyJointLimitConstraint.h>
#include <BulletDynamics/Featherstone/btMultiBodyLinkCollider.h>

#ifdef _WIN32
  #define BW_API extern "C" __declspec(dllexport)
#else
  #define BW_API extern "C"
#endif

// ============================================================================
//  Klassieke Bullet 2 helpers
// ============================================================================

static inline btMatrix3x3 basisFromAxisZ(const btVector3& axisZ)
{
    btVector3 z = axisZ;
    if (z.fuzzyZero()) z = btVector3(0,0,1);
    z.normalize();
    btVector3 x = (btFabs(z.x()) > btScalar(0.9)) ? btVector3(0,1,0) : btVector3(1,0,0);
    btVector3 y = z.cross(x).normalized();
    x = y.cross(z).normalized();
    return btMatrix3x3(x.x(), y.x(), z.x(),
                       x.y(), y.y(), z.y(),
                       x.z(), y.z(), z.z());
}

static inline btRigidBody* makeBox(btDiscreteDynamicsWorld* w,
                                   const btVector3& halfExt,
                                   btScalar mass,
                                   const btVector3& pos)
{
    btCollisionShape* shape = new btBoxShape(halfExt);
    btVector3 inertia(0,0,0);
    if (mass>0) shape->calculateLocalInertia(mass,inertia);
    btTransform tr; tr.setIdentity(); tr.setOrigin(pos);
    btDefaultMotionState* ms = new btDefaultMotionState(tr);
    btRigidBody::btRigidBodyConstructionInfo ci(mass, ms, shape, inertia);
    btRigidBody* body = new btRigidBody(ci);
    w->addRigidBody(body);
    return body;
}

static inline btVector3 mbBoxInertia(btScalar m, btScalar hx, btScalar hy, btScalar hz)
{
    const btScalar wx=2*hx, wy=2*hy, wz=2*hz;
    return btVector3((m/12)*(wy*wy+wz*wz),
                     (m/12)*(wx*wx+wz*wz),
                     (m/12)*(wx*wx+wy*wy));
}

// ============================================================================
//  Exportblok –  één extern "C" voor alles
// ============================================================================

#ifdef __cplusplus
extern "C" {
#endif

// --------------------------------------------------------------------
//  BW_*  (klassieke rigid-body wereld)
// --------------------------------------------------------------------

struct BWWorldPack {
    btDefaultCollisionConfiguration*   cfg   {nullptr};
    btCollisionDispatcher*             disp  {nullptr};
    btBroadphaseInterface*             broad {nullptr};
    btSequentialImpulseConstraintSolver* solv{nullptr};
    btDiscreteDynamicsWorld*           world {nullptr};
};

BW_API void* __cdecl BW_CreateWorld()
{
    auto* p = new BWWorldPack;
    p->cfg   = new btDefaultCollisionConfiguration();
    p->disp  = new btCollisionDispatcher(p->cfg);
    p->broad = new btDbvtBroadphase();
    p->solv  = new btSequentialImpulseConstraintSolver();
    p->world = new btDiscreteDynamicsWorld(p->disp,p->broad,p->solv,p->cfg);
    p->world->setGravity(btVector3(0,-9.81,0));
    return p;
}

BW_API void __cdecl BW_DestroyWorld(void* h)
{
    if (!h) return;
    auto* p = (BWWorldPack*)h;
    delete p->world; delete p->solv; delete p->broad; delete p->disp; delete p->cfg; delete p;
}

BW_API void __cdecl BW_SetGravity(void* h,double gx,double gy,double gz)
{
    auto* p=(BWWorldPack*)h; if(!p||!p->world)return;
    p->world->setGravity(btVector3((btScalar)gx,(btScalar)gy,(btScalar)gz));
}

BW_API void __cdecl BW_Step(void* h,double dt,int substeps)
{
    auto* p=(BWWorldPack*)h; if(!p||!p->world)return;
    const btScalar step=(btScalar)dt;
    p->world->stepSimulation(step, substeps>0?substeps:1, step);
}

// --

// --

// ============================================================================
// Solver tuning for stability
// ============================================================================
BW_API void __cdecl BW_TuneSolver(void* h, int iters, int splitImpulse, double splitThresh, double erp)
{
    auto* p = (BWWorldPack*)h;
    if(!p || !p->world) return;

    btDiscreteDynamicsWorld* w = p->world;

    // Solver iterations and split-impulse stabilization
    w->getSolverInfo().m_numIterations = iters;
    w->getSolverInfo().m_splitImpulse  = (splitImpulse != 0);
    w->getSolverInfo().m_splitImpulsePenetrationThreshold = btScalar(splitThresh);

    // ERP (Error Reduction Parameter)
    w->getSolverInfo().m_erp  = btScalar(erp);
    w->getSolverInfo().m_erp2 = btScalar(erp);
}

// --

// --

BW_API void* __cdecl BW_CreateBox(void* h,double sx,double sy,double sz,
                                  double mass,double px,double py,double pz)
{
    auto* p=(BWWorldPack*)h; if(!p||!p->world)return nullptr;
    return makeBox(p->world, btVector3((btScalar)(sx*0.5),(btScalar)(sy*0.5),(btScalar)(sz*0.5)),
                   (btScalar)mass, btVector3((btScalar)px,(btScalar)py,(btScalar)pz));
}

BW_API void __cdecl BW_GetBodyTransform(void* body,
    double* x,double* y,double* z,double* qx,double* qy,double* qz,double* qw)
{
    if(!body)return;
    btTransform tr; auto* rb=(btRigidBody*)body;
    if(rb->getMotionState()) rb->getMotionState()->getWorldTransform(tr);
    else tr = rb->getWorldTransform();
    const btVector3 p=tr.getOrigin(); const btQuaternion q=tr.getRotation();
    if(x)*x=p.x(); if(y)*y=p.y(); if(z)*z=p.z();
    if(qx)*qx=q.x(); if(qy)*qy=q.y(); if(qz)*qz=q.z(); if(qw)*qw=q.w();
}

// ------

// ---- hinge (scharnier) ----
// world-pivots en world-as; limits in radians; motor optioneel
BW_API void* __cdecl BW_CreateHinge(void* h, void* a, void* b,
                                    double pax,double pay,double paz,
                                    double pbx,double pby,double pbz,
                                    double ax,double ay,double az,
                                    double limLow, double limHigh,
                                    int enableMotor,
                                    double targetSpeed,
                                    double maxTorque)
{
    auto* p = (BWWorldPack*)h;
    if(!p || !p->world || !a || !b) return nullptr;

    auto* A = (btRigidBody*)a;
    auto* B = (btRigidBody*)b;

    btTransform Awt,Bwt;
    A->getMotionState()->getWorldTransform(Awt);
    B->getMotionState()->getWorldTransform(Bwt);

    btVector3 axisW((btScalar)ax,(btScalar)ay,(btScalar)az); axisW.normalize();
    btVector3 pivotW_A((btScalar)pax,(btScalar)pay,(btScalar)paz);
    btVector3 pivotW_B((btScalar)pbx,(btScalar)pby,(btScalar)pbz);

    // wereld -> lokaal
    const btVector3 pivotA = Awt.inverse()*pivotW_A;
    const btVector3 pivotB = Bwt.inverse()*pivotW_B;
    const btVector3 axisA  = Awt.getBasis().inverse()*axisW;
    const btVector3 axisB  = Bwt.getBasis().inverse()*axisW;

    auto* hinge = new btHingeConstraint(*A,*B, pivotA, pivotB, axisA, axisB, true);
    hinge->setLimit((btScalar)limLow, (btScalar)limHigh, btScalar(0.2), btScalar(0.1), btScalar(1.0));
    hinge->enableAngularMotor(enableMotor!=0, (btScalar)targetSpeed, (btScalar)maxTorque);

    p->world->addConstraint(hinge, true);
    return (void*)hinge;
}

BW_API void __cdecl BW_SetHingeMotor(void* hinge, int enable, double speed, double maxTorque) {
    if(!hinge) return;
    ((btHingeConstraint*)hinge)->enableAngularMotor(enable!=0, (btScalar)speed, (btScalar)maxTorque);
}


// ------

// ===== Classic BW_* helpers (rigid bodies) =====

// Demping (lineair & angulair)
BW_API void __cdecl BW_SetDamping(void* body, double lin, double ang)
{
    if (!body) return;
    auto* rb = static_cast<btRigidBody*>(body);
    rb->setDamping((btScalar)lin, (btScalar)ang);
    rb->activate(true);
}

// Wrijving (incl. roll/spin als zachte default)
BW_API void __cdecl BW_SetFriction(void* body, double mu)
{
    if (!body) return;
    auto* rb = static_cast<btRigidBody*>(body);
    rb->setFriction((btScalar)mu);
    rb->setRollingFriction((btScalar)(0.1*mu));
    rb->setSpinningFriction((btScalar)(0.1*mu));
    rb->activate(true);
}

// Restitutie (bounce)
BW_API void __cdecl BW_SetRestitution(void* body, double e)
{
    if (!body) return;
    static_cast<btRigidBody*>(body)->setRestitution((btScalar)e);
}

// Snelheden direct zetten
BW_API void __cdecl BW_SetLinearVelocity(void* body, double vx, double vy, double vz)
{
    if (!body) return;
    auto* rb = static_cast<btRigidBody*>(body);
    rb->setLinearVelocity(btVector3((btScalar)vx,(btScalar)vy,(btScalar)vz));
    rb->activate(true);
}

BW_API void __cdecl BW_SetAngularVelocity(void* body, double wx, double wy, double wz)
{
    if (!body) return;
    auto* rb = static_cast<btRigidBody*>(body);
    rb->setAngularVelocity(btVector3((btScalar)wx,(btScalar)wy,(btScalar)wz));
    rb->activate(true);
}

// Impulsen/krachten
BW_API void __cdecl BW_ApplyCentralImpulse(void* body, double ix, double iy, double iz)
{
    if (!body) return;
    auto* rb = static_cast<btRigidBody*>(body);
    rb->applyCentralImpulse(btVector3((btScalar)ix,(btScalar)iy,(btScalar)iz));
    rb->activate(true);
}

BW_API void __cdecl BW_ApplyTorqueImpulse(void* body, double tx, double ty, double tz)
{
    if (!body) return;
    auto* rb = static_cast<btRigidBody*>(body);
    rb->applyTorqueImpulse(btVector3((btScalar)tx,(btScalar)ty,(btScalar)tz));
    rb->activate(true);
}

// Slaap/activatie‐gedrag (states uit btCollisionObject.h)
BW_API void __cdecl BW_SetActivation(void* body, int state)
{
    if (!body) return;
    static_cast<btRigidBody*>(body)->setActivationState(state); // bv. 1=ACTIVE_TAG, 4=DISABLE_DEACTIVATION
}

BW_API void __cdecl BW_SetSleepingThresholds(void* body, double lin, double ang)
{
    if (!body) return;
    static_cast<btRigidBody*>(body)->setSleepingThresholds((btScalar)lin,(btScalar)ang);
}

// Kinematic toggle (collision maar geen dynamica door solver)
BW_API void __cdecl BW_SetKinematic(void* body, int enable)
{
    if (!body) return;
    auto* rb = static_cast<btRigidBody*>(body);
    int flags = rb->getCollisionFlags();
    if (enable)
    {
        flags |= btCollisionObject::CF_KINEMATIC_OBJECT;
        rb->setCollisionFlags(flags);
        rb->setActivationState(DISABLE_DEACTIVATION);
    }
    else
    {
        flags &= ~btCollisionObject::CF_KINEMATIC_OBJECT;
        rb->setCollisionFlags(flags);
        rb->setActivationState(ACTIVE_TAG);
    }
    rb->activate(true);
}

// ------

// ------------------------------------------------------
//  BW_CreateGroundPlane  (oneindig vlak op y = planeY)
// ------------------------------------------------------
BW_API void* __cdecl BW_CreateGroundPlane(void* worldPtr, double planeY)
{
    auto* p = (BWWorldPack*)worldPtr;
    if(!p || !p->world) return nullptr;

    // n·x + d = 0 → d = -planeY, normaal = (0,1,0)
    btCollisionShape* shape = new btStaticPlaneShape(btVector3(0,1,0), (btScalar)(-planeY));
    btTransform tr;
    tr.setIdentity();
    tr.setOrigin(btVector3(0,(btScalar)planeY,0));

    btDefaultMotionState* motionState = new btDefaultMotionState(tr);
    btRigidBody::btRigidBodyConstructionInfo ci(0.0, motionState, shape, btVector3(0,0,0));
    btRigidBody* body = new btRigidBody(ci);
    body->setFriction(btScalar(1.3f));
    body->setRestitution(btScalar(0.0f));

    p->world->addRigidBody(body);
    return (void*)body;
}

// ------------------------------------------------------
//  BW_SetHingeMotorSpeed  — verandert alleen de target velocity (rad/s)
//  (Motor moet aan staan; enable 1x via BW_SetHingeMotor(...,1,...))
// ------------------------------------------------------
BW_API void __cdecl BW_SetHingeMotorSpeed(void* hingePtr, double speed)
{
    if(!hingePtr) return;
    btHingeConstraint* hinge = static_cast<btHingeConstraint*>(hingePtr);
    hinge->setMotorTargetVelocity((btScalar)speed);
}

// (optioneel handig) los de koppelcap kunnen veranderen
BW_API void __cdecl BW_SetHingeMaxTorque(void* hingePtr, double maxTorque)
{
    if(!hingePtr) return;
    btHingeConstraint* hinge = static_cast<btHingeConstraint*>(hingePtr);
    hinge->setMaxMotorImpulse((btScalar)maxTorque);
}

// ------------------------------------------------------
//  BW_SetHingeLimit — runtime limieten instellen
//  lower/upper in radialen; extra tuning via softness/bias/relaxation
// ------------------------------------------------------
BW_API void __cdecl BW_SetHingeLimit(void* hingePtr,
                                     double lower, double upper,
                                     double softness, double biasFactor, double relaxation)
{
    if(!hingePtr) return;
    btHingeConstraint* hinge = static_cast<btHingeConstraint*>(hingePtr);
    hinge->setLimit((btScalar)lower,
                    (btScalar)upper,
                    (btScalar)softness,
                    (btScalar)biasFactor,
                    (btScalar)relaxation);
}

// VERVANGER: expliciete lokale frames ipv (pivot,axis)
BW_API void* __cdecl BW_CreateHingeLocal(void* worldPtr,
    void* bodyA, void* bodyB,
    double axA, double ayA, double azA,        // local pivot in A
    double axB, double ayB, double azB,        // local pivot in B
    double axisWx, double axisWy, double axisWz,   // gewenste wereld-as
    double limLow, double limHigh,
    int enableMotor, double targetSpeed, double maxTorque)
{
    if(!worldPtr || !bodyA || !bodyB) return nullptr;
    auto* pack = static_cast<BWWorldPack*>(worldPtr);
    if(!pack->world) return nullptr;

    auto* A = static_cast<btRigidBody*>(bodyA);
    auto* B = static_cast<btRigidBody*>(bodyB);

    // wereld-as → lokale as (per body)
    btVector3 axisW((btScalar)axisWx,(btScalar)axisWy,(btScalar)axisWz);
    if(axisW.fuzzyZero()) axisW = btVector3(0,0,1);
    axisW.normalize();

    const btTransform Awt = A->getCenterOfMassTransform();
    const btTransform Bwt = B->getCenterOfMassTransform();

    btVector3 axisA = Awt.getBasis().transpose() * axisW; axisA.normalize();
    btVector3 axisB = Bwt.getBasis().transpose() * axisW; axisB.normalize();

    // lokale frames (pivot + volledige basis)
    btTransform frameA, frameB;
    frameA.setIdentity();
    frameB.setIdentity();
    frameA.setOrigin( btVector3((btScalar)axA,(btScalar)ayA,(btScalar)azA) );
    frameB.setOrigin( btVector3((btScalar)axB,(btScalar)ayB,(btScalar)azB) );
    frameA.setBasis( basisFromAxisZ(axisA) );
    frameB.setBasis( basisFromAxisZ(axisB) );

    // useReferenceFrameA = true (limieten in A-frame)
    btHingeConstraint* hinge = new btHingeConstraint(*A, *B, frameA, frameB, true);
    hinge->setLimit((btScalar)limLow,(btScalar)limHigh,(btScalar)0.2,(btScalar)0.1,(btScalar)1.0);
    hinge->enableAngularMotor(enableMotor!=0,(btScalar)targetSpeed,(btScalar)maxTorque);

    pack->world->addConstraint(hinge, true);
    return hinge;
}

// --

//  -- extern "C" {

// ============================================================================
// Hinge limit softness/bias/relaxation adjustment
// ============================================================================
BW_API void __cdecl BW_SetHingeLimitParams(void* hingePtr, double softness, double bias, double relaxation)
{
    if(!hingePtr) return;
    btHingeConstraint* h = static_cast<btHingeConstraint*>(hingePtr);

    h->setLimit(h->getLowerLimit(), h->getUpperLimit(),
                btScalar(softness), btScalar(bias), btScalar(relaxation));
}

// BW_CreateHingeAtWorldPivot – direct in BulletWrapper.cpp plakken
BW_API void* __cdecl BW_CreateHingeAtWorldPivot(void* h,
    void* bodyA, void* bodyB,
    double px, double py, double pz,
    double ax, double ay, double az,
    double low, double high,
    int enableMotor, double targetSpeed, double maxImpulse)
{
    auto* p = (BWWorldPack*)h;
    if (!p || !p->world || !bodyA || !bodyB) return nullptr;

    btRigidBody* rbA = (btRigidBody*)bodyA;
    btRigidBody* rbB = (btRigidBody*)bodyB;

    btVector3 pivotW((btScalar)px,(btScalar)py,(btScalar)pz);
    btVector3 axisW((btScalar)ax,(btScalar)ay,(btScalar)az);
    if (axisW.fuzzyZero()) axisW = btVector3(0,0,1);
    axisW.normalize();

    const btTransform Awt = rbA->getCenterOfMassTransform();
    const btTransform Bwt = rbB->getCenterOfMassTransform();

    const btVector3 pivotA = Awt.inverse() * pivotW;
    const btVector3 pivotB = Bwt.inverse() * pivotW;
    btVector3 axisA = Awt.getBasis().inverse() * axisW; axisA.normalize();
    btVector3 axisB = Bwt.getBasis().inverse() * axisW; axisB.normalize();

    btHingeConstraint* hinge =
        new btHingeConstraint(*rbA, *rbB, pivotA, pivotB, axisA, axisB, false);

    hinge->setLimit((btScalar)low, (btScalar)high);
    hinge->enableAngularMotor(enableMotor!=0, (btScalar)targetSpeed, (btScalar)maxImpulse);

    p->world->addConstraint(hinge, true);
    return hinge;
}


// ------

// --------------------------------------------------------------------
//  BW_MB_*  (Bullet 2 MultiBody / Featherstone)
// --------------------------------------------------------------------

BW_API void* __cdecl BW_MB_CreateWorld()
{
    auto* cfg   = new btDefaultCollisionConfiguration();
    auto* disp  = new btCollisionDispatcher(cfg);
    auto* broad = new btDbvtBroadphase();
    auto* solv  = new btMultiBodyConstraintSolver();
    auto* wrld  = new btMultiBodyDynamicsWorld(disp,broad,solv,cfg);
    wrld->setGravity(btVector3(0,-9.81,0));
    wrld->getSolverInfo().m_numIterations=120;
    return wrld;
}

BW_API void  __cdecl BW_MB_DestroyWorld(void* W)
{ delete static_cast<btMultiBodyDynamicsWorld*>(W); }

BW_API void  __cdecl BW_MB_SetGravity(void* W,double gx,double gy,double gz)
{
    auto* wrld=static_cast<btMultiBodyDynamicsWorld*>(W);
    if(!wrld)return;
    wrld->setGravity(btVector3((btScalar)gx,(btScalar)gy,(btScalar)gz));
}

BW_API void  __cdecl BW_MB_Step(void* W,double dt,long substeps)
{
    auto* wrld=static_cast<btMultiBodyDynamicsWorld*>(W);
    if(!wrld)return;
    const int n=substeps>0?(int)substeps:1;
    const btScalar h=(btScalar)(dt/n);
    for(int i=0;i<n;++i)wrld->stepSimulation(h,0);
}

BW_API void* __cdecl BW_MB_CreateGroundBox(void* W,
    double sx,double sy,double sz,double px,double py,double pz)
{
    auto* wrld=static_cast<btMultiBodyDynamicsWorld*>(W);
    if(!wrld)return nullptr;
    btCollisionShape* shape=new btBoxShape(btVector3((btScalar)(sx*0.5),
                                                     (btScalar)(sy*0.5),
                                                     (btScalar)(sz*0.5)));
    btTransform T;T.setIdentity();T.setOrigin(btVector3((btScalar)px,(btScalar)py,(btScalar)pz));
    auto* ms=new btDefaultMotionState(T);
    btRigidBody::btRigidBodyConstructionInfo ci(0.0,ms,shape);
    auto* rb=new btRigidBody(ci);
    wrld->addRigidBody(rb);
    return rb;
}

// -

// Maak de base met 1-link capaciteit zodat link 0 veilig kan worden aangemaakt.
// Let op: we FINALIZE hier NIET; finalize gebeurt in jouw AddRevolute-link of later.
BW_API void* __cdecl BW_MB_CreateBaseBox(void* W,
    double hx,double hy,double hz,double mass,
    double px,double py,double pz,int fixedBase)
{
    auto* wrld = static_cast<btMultiBodyDynamicsWorld*>(W);
    if (!wrld) return nullptr;

    // simpele box-inertia van de base
    const btVector3 inertia(
        (btScalar)((mass/12.0)*((2*hy)*(2*hy)+(2*hz)*(2*hz))),
        (btScalar)((mass/12.0)*((2*hx)*(2*hx)+(2*hz)*(2*hz))),
        (btScalar)((mass/12.0)*((2*hx)*(2*hx)+(2*hy)*(2*hy)))
    );

    // *** BELANGRIJK: n_links = 1 i.p.v. 0 ***
    btMultiBody* mb = new btMultiBody(
        /*n_links*/ 1,
        (btScalar)mass,
        inertia,
        (fixedBase!=0),
        /*canSleep*/ false);

    mb->setBaseWorldTransform(btTransform(
        btQuaternion(0,0,0,1),
        btVector3((btScalar)px,(btScalar)py,(btScalar)pz)));

    mb->setHasSelfCollision(true);
    // GEEN finalize hier; GEEN addMultiBody hier; GEEN colliders hier
    // (die kun je later toevoegen wanneer alles staat)

    return mb;
}

// -

// --

// --- 1) Base zonder direct aan de wereld toe te voegen ---
BW_API void* __cdecl BW_MB_CreateBaseBox_NoWorld(void* W,
    double hx,double hy,double hz,double mass,
    double px,double py,double pz,int fixedBase)
{
    auto* wrld = static_cast<btMultiBodyDynamicsWorld*>(W);
    if (!wrld) return nullptr;

    const btVector3 inertia(
        (btScalar)((mass/12.0)*((2*hy)*(2*hy)+(2*hz)*(2*hz))),
        (btScalar)((mass/12.0)*((2*hx)*(2*hx)+(2*hz)*(2*hz))),
        (btScalar)((mass/12.0)*((2*hx)*(2*hx)+(2*hy)*(2*hy)))
    );

    btMultiBody* mb = new btMultiBody(0,(btScalar)mass,inertia,(fixedBase!=0),/*canSleep*/false);
    mb->setBaseWorldTransform(btTransform(btQuaternion(0,0,0,1),
                             btVector3((btScalar)px,(btScalar)py,(btScalar)pz)));
    mb->setHasSelfCollision(true);
    // *** LET OP: nog GEEN addMultiBody en finalize pas na alle links ***
    return mb;
}

// --- 2) Pas op het einde in de wereld plaatsen (na alle setupRevolute()) ---
BW_API void __cdecl BW_MB_AddMultiBodyToWorld(void* W, void* MB)
{
    auto* wrld = static_cast<btMultiBodyDynamicsWorld*>(W);
    auto* mb   = static_cast<btMultiBody*>(MB);
    if (!wrld || !mb) return;

    // finalize pas nu
    mb->finalizeMultiDof();
    mb->setCanSleep(false);
    mb->wakeUp();

    wrld->addMultiBody(mb);
    mb->wakeUp();
}

// -

// (optioneel) hulpmiddel: capacity uitlezen
BW_API int __cdecl BW_MB_GetLinkCapacity(void* MB) {
    auto* mb = static_cast<btMultiBody*>(MB);
    return mb ? mb->getNumLinks() : -1;
}

// finalize + add-to-world (aparte call)
BW_API void __cdecl BW_MB_FinalizeAndAdd(void* W, void* MB) {
    auto* wrld = static_cast<btMultiBodyDynamicsWorld*>(W);
    auto* mb   = static_cast<btMultiBody*>(MB);
    if (!wrld || !mb) return;
    mb->finalizeMultiDof();
    mb->setCanSleep(false);
    mb->wakeUp();
    wrld->addMultiBody(mb);
    mb->wakeUp();
}

// -

// Base collider toevoegen (box), na finalize/add aanroepen
BW_API void __cdecl BW_MB_AddBaseColliderBox(void* W, void* MB,
    double hx,double hy,double hz)
{
    auto* wrld = static_cast<btMultiBodyDynamicsWorld*>(W);
    auto* mb   = static_cast<btMultiBody*>(MB);
    if (!wrld || !mb) return;

    btCollisionShape* shape = new btBoxShape(btVector3((btScalar)hx,(btScalar)hy,(btScalar)hz));

    // collider voor base (linkIndex = -1)
    btMultiBodyLinkCollider* col = new btMultiBodyLinkCollider(mb, -1);
    col->setCollisionShape(shape);
    col->setWorldTransform(mb->getBaseWorldTransform());

    wrld->addCollisionObject(col, btBroadphaseProxy::CharacterFilter, btBroadphaseProxy::AllFilter);
    mb->setBaseCollider(col);
}

// Voeg een box-collider toe voor een specifieke link (na finalize+add aanroepen)
BW_API void __cdecl BW_MB_AddLinkColliderBox(void* W, void* MB, int linkIndex,
    double hx,double hy,double hz)
{
    auto* wrld = static_cast<btMultiBodyDynamicsWorld*>(W);
    auto* mb   = static_cast<btMultiBody*>(MB);
    if (!wrld || !mb) return;
    if (linkIndex < 0 || linkIndex >= mb->getNumLinks()) return;

    btCollisionShape* shape = new btBoxShape(btVector3((btScalar)hx,(btScalar)hy,(btScalar)hz));

    // collider voor linkIndex
    btMultiBodyLinkCollider* col = new btMultiBodyLinkCollider(mb, linkIndex);
    col->setCollisionShape(shape);

    // startpositie = huidige linktransform
    const btTransform& T = mb->getLink(linkIndex).m_cachedWorldTransform;
    col->setWorldTransform(T);

    // registreren in broadphase + terugkoppelen naar MB
    wrld->addCollisionObject(col, btBroadphaseProxy::DefaultFilter, btBroadphaseProxy::AllFilter);
    mb->getLink(linkIndex).m_collider = col;
}

// -

// SAFE: alleen de joint configureren (géén collider, géén finalize/add)
BW_API int __cdecl BW_MB_AddRevoluteLinkBox(void* W, void* MB, int parent,
    double hx,double hy,double hz,double mass,
    double jx,double jy,double jz,
    double rpx,double rpy,double rpz,
    double rcx,double rcy,double rcz)
{
    auto* mb = static_cast<btMultiBody*>(MB);
    if (!mb) return -1;

    // 1) index/capaciteit: we gaan link 0 zetten → n_links moet ≥ 1
    if (mb->getNumLinks() < 1) return -2;  // base niet met n_links=1 gemaakt

    // 2) geldige parent (-1 = base)
    if (!(parent == -1 || (parent >= 0 && parent < mb->getNumLinks()))) return -3;

    // 3) as
    btVector3 axis((btScalar)jx,(btScalar)jy,(btScalar)jz);
    if (axis.fuzzyZero()) axis = btVector3(0,0,1);
    axis.normalize();

    // 4) inertia (mass==0 → (0,0,0))
    btVector3 inertia(0,0,0);
    if (mass > 0) {
        const btScalar wx = (btScalar)(2*hx), wy = (btScalar)(2*hy), wz = (btScalar)(2*hz);
        inertia = btVector3(
           (btScalar)((mass/12.0)*(wy*wy + wz*wz)),
           (btScalar)((mass/12.0)*(wx*wx + wz*wz)),
           (btScalar)((mass/12.0)*(wx*wx + wy*wy)));
    }

    const btQuaternion rotParentToThis(0,0,0,1);
    const btVector3 r_parent((btScalar)rpx,(btScalar)rpy,(btScalar)rpz);
    const btVector3 r_child ((btScalar)rcx,(btScalar)rcy,(btScalar)rcz);

    const int idx = 0;  // eerste link

    // *** JOUW HEADER: quaternion vóór axis, én laatste bool aanwezig ***
    mb->setupRevolute(idx,
        (btScalar)mass, inertia, parent,
        rotParentToThis, axis,
        r_parent, r_child,
        /*disableParentCollision*/ false);

    // géén finalize / géén add / géén colliders hier
    mb->setCanSleep(false);
    mb->wakeUp();
    return idx;
}

// -

// --

// Veilige test: zero-mass revolute link (géén collider, finalize pas later)
BW_API int __cdecl BW_MB_AddRevoluteLinkBox_ZeroMass(void* W, void* MB, int parent,
    double hx,double hy,double hz,
    double jx,double jy,double jz,
    double rpx,double rpy,double rpz,
    double rcx,double rcy,double rcz)
{
    auto* wrld = static_cast<btMultiBodyDynamicsWorld*>(W);
    auto* mb   = static_cast<btMultiBody*>(MB);
    if (!wrld || !mb) return -1;

    // mass=0 → inertia=0 → minimal risico tijdens opbouw
    const btScalar mass = btScalar(0.0);
    const btVector3 inertia(0,0,0);

    // Jouw header verwacht: quaternion vóór axis
    btVector3 axis((btScalar)jx,(btScalar)jy,(btScalar)jz);
    if (axis.fuzzyZero()) axis = btVector3(0,0,1);
    axis.normalize();

    const btQuaternion parent_to_this(0,0,0,1);
    const btVector3 r_parent((btScalar)rpx,(btScalar)rpy,(btScalar)rpz);
    const btVector3 r_child ((btScalar)rcx,(btScalar)rcy,(btScalar)rcz);

    const int idx = mb->getNumLinks();

    // *** LET OP: signatuur in jouw build: quaternion vóór axis, géén laatste bool ***
    mb->setupRevolute(idx, mass, inertia, parent,
                      parent_to_this, axis,
                      r_parent, r_child);

    // finalize nog NIET hier; pas 1x later doen met BW_MB_AddMultiBodyToWorld
    mb->setCanSleep(false);
    mb->wakeUp();
    return idx;
}

// --

// 1) Check dat de pointers geldige typen zijn (geen wrapper etc.)
BW_API int __cdecl BW_MB_CheckPtrs(void* W, void* MB) {
    auto* wrld = static_cast<btMultiBodyDynamicsWorld*>(W);
    auto* mb   = static_cast<btMultiBody*>(MB);
    if (!wrld || !mb) return -1;
    return mb->getNumLinks(); // 0 voor alleen base; >=0 = OK
}

// 2) Minimale link-aanmaak met hardcoded, VEILIGE parameters
BW_API int __cdecl BW_MB_AddRevoluteLinkBox_Min(void* W, void* MB)
{
    auto* wrld = static_cast<btMultiBodyDynamicsWorld*>(W);
    auto* mb   = static_cast<btMultiBody*>(MB);
    if (!wrld || !mb) return -1;

    const btScalar mass = 0.5;
    const btScalar hx=0.20, hy=0.05, hz=0.05;
    const btVector3 inertia(
        (mass/12.0f)*((2*hy)*(2*hy)+(2*hz)*(2*hz)),
        (mass/12.0f)*((2*hx)*(2*hx)+(2*hz)*(2*hz)),
        (mass/12.0f)*((2*hx)*(2*hx)+(2*hy)*(2*hy)));
    const btVector3 axis(0,0,1);
    const btQuaternion parent_to_this(0,0,0,1);
    const btVector3 r_parent(-0.20,0,0), r_child(+0.20,0,0);

    const int idx = mb->getNumLinks();
    mb->setupRevolute(idx, mass, inertia, -1, parent_to_this, axis, r_parent, r_child, false);
    mb->finalizeMultiDof();
    mb->setCanSleep(false);
    mb->wakeUp();
    return idx;         // << nog GEEN collider
}

BW_API int __cdecl BW_MB_AddRevoluteLinkBox_MinStub(void* W, void* MB)
{
    // raakt Bullet niet, schrijft niks – altijd veilig
    return 123;
}

// -----

// --

// -

// === Limits / constraints (Featherstone) ===
#include <BulletDynamics/Featherstone/btMultiBodyJointLimitConstraint.h>

// voeg een limit toe: lower..upper in radians
BW_API void* __cdecl BW_MB_AddLimit(void* W, void* MB, int linkIndex,
                                    double lo, double hi)
{
    auto* wrld = static_cast<btMultiBodyDynamicsWorld*>(W);
    auto* mb   = static_cast<btMultiBody*>(MB);
    if (!wrld || !mb || linkIndex < 0 || linkIndex >= mb->getNumLinks()) return nullptr;

    auto* lim = new btMultiBodyJointLimitConstraint(mb, linkIndex,
                                                    (btScalar)lo, (btScalar)hi);
    wrld->addMultiBodyConstraint(lim);
    mb->wakeUp();
    return lim;
}

// vervang bestaande limit door een nieuwe (handig voor runtime retune)
BW_API void* __cdecl BW_MB_ReplaceLimit(void* W, void* MB, void* oldLimit,
                                        int linkIndex, double lo, double hi)
{
    auto* wrld = static_cast<btMultiBodyDynamicsWorld*>(W);
    auto* mb   = static_cast<btMultiBody*>(MB);
    if (!wrld || !mb || linkIndex < 0 || linkIndex >= mb->getNumLinks()) return nullptr;

    if (oldLimit) { wrld->removeMultiBodyConstraint((btMultiBodyConstraint*)oldLimit);
                    delete (btMultiBodyConstraint*)oldLimit; }

    auto* lim = new btMultiBodyJointLimitConstraint(mb, linkIndex,
                                                    (btScalar)lo, (btScalar)hi);
    wrld->addMultiBodyConstraint(lim);
    mb->wakeUp();
    return lim;
}

// constraint verwijderen (als je ‘m later wilt uitzetten)
BW_API void __cdecl BW_MB_RemoveConstraint(void* W, void* cons)
{
    auto* wrld = static_cast<btMultiBodyDynamicsWorld*>(W);
    auto* C    = static_cast<btMultiBodyConstraint*>(cons);
    if (!wrld || !C) return;
    wrld->removeMultiBodyConstraint(C);
    delete C;
}

// -

BW_API void* __cdecl BW_MB_AddMotor(void* W,void* MB,int linkIndex,
                                    double targetVel,double maxImpulse)
{
    auto* wrld=static_cast<btMultiBodyDynamicsWorld*>(W);
    auto* mb=static_cast<btMultiBody*>(MB);
    if(!wrld||!mb||linkIndex<0)return nullptr;
    auto* m=new btMultiBodyJointMotor(mb,linkIndex,(btScalar)targetVel,(btScalar)maxImpulse);
    m->setErp((btScalar)0.2);
    wrld->addMultiBodyConstraint(m);
    mb->wakeUp();
    return m;
}

BW_API void __cdecl BW_MB_SetVelocityMotor(void* motor,
                                           double targetVel,double maxImpulse,double erp)
{
    auto* m=static_cast<btMultiBodyJointMotor*>(motor);
    if(!m)return;
    m->setVelocityTarget((btScalar)targetVel);
    m->setMaxAppliedImpulse((btScalar)maxImpulse);
    m->setErp((btScalar)erp);
}

BW_API void __cdecl BW_MB_GetBaseTransform(void* MB,
    double& x,double& y,double& z,double& qx,double& qy,double& qz,double& qw)
{
    auto* mb=static_cast<btMultiBody*>(MB);
    if(!mb){x=y=z=qx=qy=qz=qw=0;return;}
    const btTransform& T=mb->getBaseWorldTransform();
    const btVector3 p=T.getOrigin(); const btQuaternion q=T.getRotation();
    x=p.x(); y=p.y(); z=p.z(); qx=q.x(); qy=q.y(); qz=q.z(); qw=q.w();
}

// -

BW_API void __cdecl BW_MB_GetLinkTransform(void* MB, int linkIndex,
    double& x,double& y,double& z, double& qx,double& qy,double& qz,double& qw)
{
    auto* mb = static_cast<btMultiBody*>(MB);
    // default-zeros
    x=y=z=qx=qy=qz=0.0; qw=1.0;

    if (!mb) return;
    if (linkIndex < 0 || linkIndex >= mb->getNumLinks()) return;

    const btTransform& T = mb->getLink(linkIndex).m_cachedWorldTransform;
    const btVector3 p = T.getOrigin();
    const btQuaternion q = T.getRotation();

    x = p.x(); y = p.y(); z = p.z();
    qx = q.x(); qy = q.y(); qz = q.z(); qw = q.w();
}

// -

BW_API void __cdecl BW_MB_GetJointState(void* MB,int linkIndex,
    double& angle,double& velocity)
{
    auto* mb=static_cast<btMultiBody*>(MB);
    if(!mb||linkIndex<0||linkIndex>=mb->getNumLinks()){angle=velocity=0;return;}
    angle=(double)mb->getJointPosMultiDof(linkIndex)[0];
    velocity=(double)mb->getJointVelMultiDof(linkIndex)[0];
}

#ifdef __cplusplus
} // extern "C"
#endif