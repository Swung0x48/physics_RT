/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//		     Physics Collision Detection
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "PhysicsSDK.h"

#include "CKIpionManager.h"

CKObjectDeclaration *FillBehaviorPhysicsCollDetectionDecl();

CKERROR CreatePhysicsCollDetectionProto(CKBehaviorPrototype **pproto);

int PhysicsCollDetection(const CKBehaviorContext &behcontext);

CKERROR PhysicsCollDetectionCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorPhysicsCollDetectionDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("PhysicsCollDetection");
    od->SetDescription("PhysicsCollDetection");
    od->SetCategory("Physics");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x7435488d, 0x201d1188));
    od->SetAuthorGuid(TERRATOOLS_GUID);
    od->SetAuthorName("Terratools");
    od->SetVersion(0x00010001);
    od->SetCreationFunction(CreatePhysicsCollDetectionProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    od->NeedManager(TT_PHYSICS_MANAGER_GUID);
    return od;
}

CKERROR CreatePhysicsCollDetectionProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("PhysicsCollDetection");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("Create");
    proto->DeclareInput("Stop");

    proto->DeclareOutput("Collision");

    proto->DeclareInParameter("Min Speed m/s", CKPGUID_FLOAT, "0.3");
    proto->DeclareInParameter("Max Speed m/s", CKPGUID_FLOAT, "10.0");
    proto->DeclareInParameter("Sleep afterwards", CKPGUID_FLOAT, "0.5");
    proto->DeclareInParameter("Collision ID", CKPGUID_INT, "1");

    proto->DeclareOutParameter("Entity", CKPGUID_3DENTITY);
    proto->DeclareOutParameter("Speed (0-1)", CKPGUID_FLOAT);
    proto->DeclareOutParameter("Collision Normal World", CKPGUID_VECTOR);
    proto->DeclareOutParameter("Position World", CKPGUID_VECTOR);

    proto->DeclareLocalParameter("IVP_Handle", CKPGUID_POINTER);

    proto->DeclareSetting("Use Collision ID", CKPGUID_BOOL, "FALSE");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(PhysicsCollDetection);

    proto->SetBehaviorFlags(CKBEHAVIOR_TARGETABLE);
    proto->SetBehaviorCallbackFct(PhysicsCollDetectionCallBack);

    *pproto = proto;
    return CK_OK;
}

#define MIN_SPEED 0
#define MAX_SPEED 1
#define SLEEP_AFTERWARDS 2
#define COLLISION_ID 3

#define ENTITY 0
#define SPEED 1
#define COLLISION_NORMAL_WORLD 2
#define POSITION_WORLD 3

class PhysicsCollDetectionListener : public IVP_Listener_Collision
{
public:
    PhysicsCollDetectionListener(float sleepAfterwards, float minSpeed, float maxSpeed,
                                 IVP_Real_Object *obj, CKIpionManager *manager, CKBehavior *beh, int collisionID)
        : IVP_Listener_Collision(IVP_LISTENER_COLLISION_CALLBACK_POST_COLLISION |
                                 IVP_LISTENER_COLLISION_CALLBACK_OBJECT_DELETED),
          m_Time(0),
          m_SleepAfterwards(sleepAfterwards),
          m_MinSpeed(minSpeed),
          m_MaxSpeed(maxSpeed),
          m_RealObject(obj),
          m_IpionManager(manager),
          m_BehaviorID(beh ? beh->GetID() : 0),
          m_CollisionID(collisionID)
    {
        obj->add_listener_collision(this);
    }

    ~PhysicsCollDetectionListener()
    {
        if (m_RealObject)
            m_RealObject->remove_listener_collision(this);

        CKBehavior *beh = GetBehavior();
        if (beh)
        {
            PhysicsCollDetectionListener *listener = NULL;
            beh->SetLocalParameterValue(0, &listener);
        }
    }

    CKBehavior *GetBehavior() const
    {
        if (!m_IpionManager || !m_IpionManager->m_Context || m_BehaviorID == 0)
            return NULL;

        CKObject *obj = m_IpionManager->m_Context->GetObject(m_BehaviorID);
        if (!obj || !CKIsChildClassOf(obj, CKCID_BEHAVIOR))
            return NULL;

        return (CKBehavior *)obj;
    }

    void event_post_collision(IVP_Event_Collision *collision)
    {
        CKBehavior *beh = GetBehavior();
        if (!beh)
            return;

        IVP_Contact_Situation *situation = collision->contact_situation;
        IVP_Real_Object *obj = situation->objects[0];
        if (obj == m_RealObject)
            obj = situation->objects[1];

        CK3dEntity *ent = (CK3dEntity *)obj->client_data;

        int collisionID = m_IpionManager->GetCollisionDetectID(ent);

        CKBOOL useCollisionID = FALSE;
        beh->GetLocalParameterValue(1, &useCollisionID);
        if (useCollisionID && m_CollisionID != collisionID)
            return;

        PhysicsObject *po = m_IpionManager->GetPhysicsObject(ent, FALSE);
        if (!po)
            return;

        if (beh->IsOutputActive(0) ||
            m_IpionManager->GetSimulationTime() - m_Time < m_SleepAfterwards)
            return;

        double sl = situation->speed.real_length();
        if (sl <= m_MinSpeed)
            return;

        float speed;
        if (sl < 0.0001f)
        {
            speed = 0.0001f;
        }
        else if (m_MaxSpeed < 0.0001f)
        {
            speed = 1.0f;
        }
        else
        {
            speed = (float)sl / m_MaxSpeed;
            if (speed > 1.0f)
                speed = 1.0f;
        }

        beh->SetOutputParameterObject(ENTITY, ent);
        beh->SetOutputParameterValue(SPEED, &speed);

        const float normalSign = (situation->objects[0] != m_RealObject) ? -1.0f : 1.0f;
        VxVector collisionNormalWorld((float)situation->surf_normal.k[0] * normalSign,
                                      (float)situation->surf_normal.k[1] * normalSign,
                                      (float)situation->surf_normal.k[2] * normalSign);
        beh->SetOutputParameterValue(COLLISION_NORMAL_WORLD, &collisionNormalWorld);

        VxVector positionWorld((float)situation->contact_point_ws.k[0],
                               (float)situation->contact_point_ws.k[1],
                               (float)situation->contact_point_ws.k[2]);
        beh->SetOutputParameterValue(POSITION_WORLD, &positionWorld);

        m_Time = m_IpionManager->GetSimulationTime();

        beh->ActivateOutput(0, TRUE);
    }

    void event_collision_object_deleted(IVP_Real_Object *obj)
    {
        if (obj == m_RealObject)
        {
            m_RealObject->remove_listener_collision(this);
            m_RealObject = NULL;
        }
    }

    IVP_Time m_Time;
    float m_SleepAfterwards;
    float m_MinSpeed;
    float m_MaxSpeed;
    IVP_Real_Object *m_RealObject;
    CKIpionManager *m_IpionManager;
    CK_ID m_BehaviorID;
    int m_CollisionID;
    int field_2C;
};

class PhysicsCollDetectionCallback : public PhysicsCallback
{
public:
    PhysicsCollDetectionCallback(CKIpionManager *pm, CKBehavior *beh) : PhysicsCallback(pm, beh, 2) {}

    virtual int Execute()
    {
        CKBehavior *beh = GetBehavior();
        if (!beh)
            return 1;

        CK3dEntity *ent = (CK3dEntity *)beh->GetTarget();
        if (!ent)
            return 1;

        float minSpeed = 0.3f;
        beh->GetInputParameterValue(MIN_SPEED, &minSpeed);

        float maxSpeed = 0.3f;
        beh->GetInputParameterValue(MAX_SPEED, &maxSpeed);

        float sleepAfterwards = 0.5f;
        beh->GetInputParameterValue(SLEEP_AFTERWARDS, &sleepAfterwards);

        int collisionID = 1;
        beh->GetInputParameterValue(COLLISION_ID, &collisionID);

        PhysicsObject *po = m_IpionManager->GetPhysicsObject(ent, TRUE);
        if (!po)
            return 0;

        IVP_Real_Object *obj = po->m_RealObject;

        PhysicsCollDetectionListener *listener = new PhysicsCollDetectionListener(sleepAfterwards, minSpeed, maxSpeed,
                                                                                  obj, m_IpionManager, beh,
                                                                                  collisionID);

        beh->SetLocalParameterValue(0, &listener);

        return 1;
    }
};

PhysicsCallback *BmmoMakeCallback_CollisionDetection(CKIpionManager *man, CKBehavior *beh)
{
    return new PhysicsCollDetectionCallback(man, beh);
}

int PhysicsCollDetection(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;
    CKIpionManager *manager = CKIpionManager::GetManager(context);
    if (manager && (beh->IsInputActive(0) || beh->IsInputActive(1)))
        manager->ClearBehaviorCallbacks(beh->GetID());

    if (beh->IsInputActive(0))
    {
        PhysicsCollDetectionListener *listener = NULL;
        beh->GetLocalParameterValue(0, &listener);
        if (!listener)
        {
            CK3dEntity *ent = (CK3dEntity *)beh->GetTarget();
            if (!ent)
                return CKBR_OWNERERROR;

            CKIpionManager *man = CKIpionManager::GetManager(context);
            if (!man || !man->GetEnvironment() || !man->m_PreSimulateCallbacks)
                return CKBR_GENERICERROR;
            man->GetPhysicsObject(ent, TRUE);

            PhysicsCollDetectionCallback *physicsCall = new PhysicsCollDetectionCallback(man, beh);
            man->m_PreSimulateCallbacks->Process(physicsCall);
        }

        beh->ActivateInput(0, FALSE);
        return CKBR_ACTIVATENEXTFRAME;
    }
    else if (beh->IsInputActive(1))
    {
        PhysicsCollDetectionListener *listener = NULL;
        beh->GetLocalParameterValue(0, &listener);
        if (listener)
        {
            delete listener;
        }

        beh->ActivateInput(1, FALSE);
        return CKBR_OK;
    }

    return CKBR_ACTIVATENEXTFRAME;
}

CKERROR PhysicsCollDetectionCallBack(const CKBehaviorContext &behcontext)
{
    if (behcontext.CallbackMessage == CKM_BEHAVIORRESET ||
        behcontext.CallbackMessage == CKM_BEHAVIORDELETE ||
        behcontext.CallbackMessage == CKM_BEHAVIORDETACH)
    {
        CKBehavior *beh = behcontext.Behavior;
        PhysicsCollDetectionListener *listener = NULL;
        beh->GetLocalParameterValue(0, &listener);
        CKIpionManager *man = CKIpionManager::GetManager(behcontext.Context);
        if (listener && man && man->GetEnvironment())
            delete listener;
        else
        {
            void *handle = NULL;
            beh->SetLocalParameterValue(0, &handle);
        }

        listener = NULL;
        beh->SetLocalParameterValue(0, &listener);
    }

    return CKBR_OK;
}

// Ballance TAS Studio savestates (common patch 0009): the block's listener as plain values, and the listener made
// again from them. The listener lives on the body's IVP object and its last hit time gates the block's output, so a
// restore to a time the block listened (its body made again, or the level ended since) must give it back.
struct BtsCollDetectionImage
{
    int exists;               // the block holds a listener
    CK_ID body;               // the entity of the body it listens to (0: that body was deleted)
    unsigned char time[16];   // m_Time as it is held
    float sleepAfterwards, minSpeed, maxSpeed;
    int collisionID;
};

void BtsCollDetectionGet(CKBehavior *beh, BtsCollDetectionImage *out)
{
    memset(out, 0, sizeof(*out));
    PhysicsCollDetectionListener *listener = NULL;
    beh->GetLocalParameterValue(0, &listener);
    if (!listener)
        return;
    out->exists = 1;
    out->body = listener->m_RealObject && listener->m_RealObject->client_data
                    ? ((CK3dEntity *)listener->m_RealObject->client_data)->GetID() : 0;
    memcpy(out->time, &listener->m_Time, sizeof(listener->m_Time) < sizeof(out->time) ? sizeof(listener->m_Time) : sizeof(out->time));
    out->sleepAfterwards = listener->m_SleepAfterwards;
    out->minSpeed = listener->m_MinSpeed;
    out->maxSpeed = listener->m_MaxSpeed;
    out->collisionID = listener->m_CollisionID;
}

// The live listener deleted and the image's made on its body (false when the body has no physics object; the block
// then holds none). An unchanged listener on the same body only gets its time back.
bool BtsCollDetectionSet(CKBehavior *beh, const BtsCollDetectionImage *in)
{
    PhysicsCollDetectionListener *listener = NULL;
    beh->GetLocalParameterValue(0, &listener);
    CKIpionManager *man = CKIpionManager::GetManager(beh->GetCKContext());
    if (listener && in->exists && listener->m_RealObject && listener->m_RealObject->client_data &&
        ((CK3dEntity *)listener->m_RealObject->client_data)->GetID() == in->body &&
        listener->m_SleepAfterwards == in->sleepAfterwards && listener->m_MinSpeed == in->minSpeed &&
        listener->m_MaxSpeed == in->maxSpeed && listener->m_CollisionID == in->collisionID)
    {
        memcpy(&listener->m_Time, in->time, sizeof(listener->m_Time));
        return true;
    }
    if (listener)
        delete listener;   // its destructor takes it off its body and clears local 0
    listener = NULL;
    beh->SetLocalParameterValue(0, &listener);
    if (!in->exists)
        return true;
    if (!man || !in->body)
        return false;
    PhysicsObjectTable::Iterator it = man->m_PhysicsObjects.Find(in->body);
    if (it == man->m_PhysicsObjects.End() || !(*it).m_RealObject)
        return false;
    listener = new PhysicsCollDetectionListener(in->sleepAfterwards, in->minSpeed, in->maxSpeed, (*it).m_RealObject, man,
                                                beh, in->collisionID);
    memcpy(&listener->m_Time, in->time, sizeof(listener->m_Time));
    beh->SetLocalParameterValue(0, &listener);
    return true;
}
