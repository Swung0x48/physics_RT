/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//		     Physics Continuous Contact
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "PhysicsSDK.h"

#include "CKIpionManager.h"

CKObjectDeclaration *FillBehaviorPhysicsContinuousContactDecl();
CKERROR CreatePhysicsContinuousContactProto(CKBehaviorPrototype **pproto);
int PhysicsContinuousContact(const CKBehaviorContext &behcontext);
CKERROR PhysicsContinuousContactCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorPhysicsContinuousContactDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("PhysicsContinuousContact");
    od->SetDescription("PhysicsContinuousContact");
    od->SetCategory("Physics");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x199e4cf1, 0x545a78fe));
    od->SetAuthorGuid(TERRATOOLS_GUID);
    od->SetAuthorName("Terratools");
    od->SetVersion(0x00010001);
    od->SetCreationFunction(CreatePhysicsContinuousContactProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    od->NeedManager(TT_PHYSICS_MANAGER_GUID);
    return od;
}

CKERROR CreatePhysicsContinuousContactProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("PhysicsContinuousContact");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("Create");
    proto->DeclareInput("Stop");

    char buf[256];
    for (int i = 1; i <= 5; ++i)
    {
        snprintf(buf, sizeof(buf), "contact on %d", i);
        proto->DeclareOutput(buf);
        snprintf(buf, sizeof(buf), "contact off %d", i);
        proto->DeclareOutput(buf);
    }

    proto->DeclareInParameter("Time Delay Start", CKPGUID_FLOAT, "0.1");
    proto->DeclareInParameter("Time Delay End", CKPGUID_FLOAT, "0.1");

    proto->DeclareSetting("Number Group Output", CKPGUID_INT, "5");

    proto->DeclareLocalParameter("IVP_Handle", CKPGUID_POINTER, "NULL");

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(PhysicsContinuousContact);

    // Retail advertises input parameters even though the settings
    // callback resizes outputs. Loaded scripts expose this flag.
    proto->SetBehaviorFlags((CK_BEHAVIOR_FLAGS)(CKBEHAVIOR_TARGETABLE | CKBEHAVIOR_INTERNALLYCREATEDINPUTPARAMS));
    proto->SetBehaviorCallbackFct(PhysicsContinuousContactCallBack);

    *pproto = proto;
    return CK_OK;
}

#define TIME_DELAY_START 0
#define TIME_DELAY_END 1

class PhysicsContactListener : public IVP_Listener_Collision
{
public:
    PhysicsContactListener(IVP_Real_Object *obj, CKIpionManager *man)
        : IVP_Listener_Collision(IVP_LISTENER_COLLISION_CALLBACK_OBJECT_DELETED |
                                 IVP_LISTENER_COLLISION_CALLBACK_FRICTION),
          m_RealObject(obj), m_IpionManager(man)
    {
        obj->add_listener_collision(this);
    }

    ~PhysicsContactListener()
    {
        if (m_RealObject)
            m_RealObject->remove_listener_collision(this);
    }

    void event_collision_object_deleted(IVP_Real_Object *obj)
    {
        if (obj == m_RealObject)
        {
            m_RealObject->remove_listener_collision(this);
            m_RealObject = NULL;
        }
    }

    virtual void event_friction_created(IVP_Event_Friction *friction)
    {
        if (!friction)
            return;

        IVP_Contact_Situation *situation = friction->contact_situation;
        IVP_Real_Object *obj = situation->objects[0];
        if (obj == m_RealObject)
            obj = situation->objects[1];

        CK3dEntity *ent = (CK3dEntity *)obj->client_data;
        if (!ent)
            return;

        int contactID = m_IpionManager->m_ContactManager->GetContactID(ent);
        if (contactID <= 0)
            return;

        ent = (CK3dEntity *)m_RealObject->client_data;
        PhysicsObject *po = m_IpionManager->GetPhysicsObject(ent, FALSE);
        if (!po)
            return;

        PhysicsContactData *data = po->m_ContactData;
        if (!data)
            return;

        int index = contactID - 1;
        if (index < 0 || index >= data->m_GroupOutputCount)
            return;

        PhysicsContactData::GroupOutput &output = data->m_GroupOutputs[index];
        output.number += 1;
        if (output.number != 1)
            return;

        if (!output.active)
        {
            bool activated = false;
            IVP_Time time = m_IpionManager->GetSimulationTime();
            PhysicsContactManager *contactManager = m_IpionManager->GetContactManager();
            for (int i = contactManager->GetRecordCount() - 1; i >= 0; --i)
            {
                PhysicsContactRecord *record = contactManager->GetRecord(i);
                if (record->m_PhysicsObject == po && record->m_Index == index &&
                    data->m_TimeDelayStart < time - record->m_Time)
                {
                    contactManager->RemoveRecord(i);
                    data->m_GroupOutputs[index].active = TRUE;
                    const int outputIndex = 2 * index;
                    CKBehavior *beh = data->GetBehavior();
                    if (beh && outputIndex < beh->GetOutputCount())
                        beh->ActivateOutput(outputIndex, TRUE);
                    activated = true;
                }
            }

            if (!activated)
                m_IpionManager->GetContactManager()->AddRecord(po, index, time);
        }
        else
        {
            m_IpionManager->GetContactManager()->RemoveRecord(po, index);
        }
    }

    virtual void event_friction_deleted(IVP_Event_Friction *friction)
    {
        if (!friction)
            return;

        IVP_Contact_Situation *situation = friction->contact_situation;
        IVP_Real_Object *obj = situation->objects[0];
        if (obj == m_RealObject)
            obj = situation->objects[1];

        CK3dEntity *ent = (CK3dEntity *)obj->client_data;
        if (!ent)
            return;

        int contactID = m_IpionManager->m_ContactManager->GetContactID(ent);
        if (contactID <= 0)
            return;

        ent = (CK3dEntity *)m_RealObject->client_data;
        PhysicsObject *po = m_IpionManager->GetPhysicsObject(ent, FALSE);
        if (!po)
            return;

        PhysicsContactData *data = po->m_ContactData;
        if (!data)
            return;

        int index = contactID - 1;
        if (index < 0 || index >= data->m_GroupOutputCount)
            return;

        PhysicsContactData::GroupOutput &output = data->m_GroupOutputs[index];
        --output.number;
        if (output.number < 0)
            output.number = 0;

        if (output.number == 0 && output.active)
            m_IpionManager->GetContactManager()->AddRecord(po, index, m_IpionManager->GetSimulationTime());
    }

private:
    IVP_Real_Object *m_RealObject;
    CKIpionManager *m_IpionManager;
};

static void ClearPhysicsContactData(CKBehavior *beh, CKIpionManager *man, PhysicsContactData *data)
{
    if (!beh || !data)
        return;

    if (man && man->GetEnvironment())
    {
        CK3dEntity *ent = (CK3dEntity *)beh->GetTarget();
        if (ent)
        {
            PhysicsObject *po = man->GetPhysicsObject(ent, FALSE);
            if (po && po->m_ContactData == data)
                po->m_ContactData = NULL;
        }
    }
    else
    {
        data->m_Listener = NULL;
        data->m_Manager = NULL;
    }

    delete data;

    PhysicsContactData *empty = NULL;
    beh->SetLocalParameterValue(1, &empty);
}

class PhysicsContinuousContactCallback : public PhysicsCallback
{
public:
    PhysicsContinuousContactCallback(CKIpionManager *man, CKBehavior *beh) : PhysicsCallback(man, beh, 2) {}

    virtual int Execute()
    {
        CKBehavior *beh = GetBehavior();
        if (!beh)
            return 1;

        CK3dEntity *ent = (CK3dEntity *)beh->GetTarget();
        if (!ent)
            return 1;

        float timeDelayStart = 0.1f;
        beh->GetInputParameterValue(TIME_DELAY_START, &timeDelayStart);

        float timeDelayEnd = 0.1f;
        beh->GetInputParameterValue(TIME_DELAY_END, &timeDelayEnd);

        int numberGroupOutput = 0;
        beh->GetLocalParameterValue(0, &numberGroupOutput);
        if (numberGroupOutput < 0)
            numberGroupOutput = 0;
        const int maxGroupOutput = beh->GetOutputCount() / 2;
        if (numberGroupOutput > maxGroupOutput)
            numberGroupOutput = maxGroupOutput;

        PhysicsObject *po = m_IpionManager->GetPhysicsObject(ent, FALSE);
        if (!po)
            return 1;

        IVP_Real_Object *obj = po->m_RealObject;

        if (po->m_ContactData)
            return 1;

        PhysicsContactData *data = new PhysicsContactData(timeDelayStart, timeDelayEnd, numberGroupOutput,
                                                          m_IpionManager->GetContactManager(), beh, po);
        po->m_ContactData = data;

        PhysicsContactListener *listener = new PhysicsContactListener(obj, m_IpionManager);
        data->m_Listener = listener;
        beh->SetLocalParameterValue(1, &data);

        return 1;
    }
};

PhysicsCallback *BmmoMakeCallback_ContinuousContact(CKIpionManager *man, CKBehavior *beh)
{
    return new PhysicsContinuousContactCallback(man, beh);
}

int PhysicsContinuousContact(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKIpionManager *callbackManager = CKIpionManager::GetManager(context);
    if (callbackManager && (beh->IsInputActive(0) || beh->IsInputActive(1)))
        callbackManager->ClearBehaviorCallbacks(beh->GetID());

    CKIpionManager *man = CKIpionManager::GetManager(context);

    if (beh->IsInputActive(0))
    {
        PhysicsContactData *data = NULL;
        beh->GetLocalParameterValue(1, &data);
        if (!data)
        {
            CK3dEntity *ent = (CK3dEntity *)beh->GetTarget();
            if (!ent)
                return CKBR_OWNERERROR;

            if (!man || !man->GetEnvironment() || !man->m_PreSimulateCallbacks)
                return CKBR_GENERICERROR;

            PhysicsContinuousContactCallback *cb = new PhysicsContinuousContactCallback(man, beh);
            man->m_PreSimulateCallbacks->Process(cb);
        }

        beh->ActivateInput(0, FALSE);
        return CKBR_ACTIVATENEXTFRAME;
    }
    else if (beh->IsInputActive(1))
    {
        PhysicsContactData *data = NULL;
        beh->GetLocalParameterValue(1, &data);
        if (data)
        {
            ClearPhysicsContactData(beh, man, data);
        }

        beh->ActivateInput(1, FALSE);
        return CKBR_OK;
    }

    return CKBR_ACTIVATENEXTFRAME;
}

CKERROR PhysicsContinuousContactCallBack(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;


    if (behcontext.CallbackMessage == CKM_BEHAVIORRESET ||
        behcontext.CallbackMessage == CKM_BEHAVIORDELETE ||
        behcontext.CallbackMessage == CKM_BEHAVIORDETACH)
    {
        PhysicsContactData *data = NULL;
        beh->GetLocalParameterValue(1, &data);
        if (data)
        {
            CKIpionManager *man = CKIpionManager::GetManager(behcontext.Context);
            ClearPhysicsContactData(beh, man, data);
        }

        void *handle = NULL;
        beh->SetLocalParameterValue(1, &handle);
        return CKBR_OK;
    }

    if (behcontext.CallbackMessage == CKM_BEHAVIORSETTINGSEDITED)
    {
        PhysicsContactData *data = NULL;
        beh->GetLocalParameterValue(1, &data);
        CKIpionManager *man = CKIpionManager::GetManager(behcontext.Context);
        if (data)
            ClearPhysicsContactData(beh, man, data);
        if (man)
            man->ClearBehaviorCallbacks(beh->GetID());
        int numberGroupOutput;
        beh->GetLocalParameterValue(0, &numberGroupOutput);

        while (beh->GetOutputCount() > 0)
            beh->DeleteOutput(0);

        char buf[256];
        for (int i = 0; i < numberGroupOutput; ++i)
        {
            snprintf(buf, sizeof(buf), "contact on %d", i + 1);
            beh->AddOutput(buf);
            snprintf(buf, sizeof(buf), "contact off %d", i + 1);
            beh->AddOutput(buf);
        }
    }

    return CKBR_OK;
}

// Ballance TAS Studio savestates (common patch 0009): the block's contact data and the contact manager's records as
// plain values, and both made again from them. The data's group outputs and the records (with their times) decide
// when the block's "contact on" and "contact off" outputs fire; a restore across the body's death or the level end
// must give them back.
#define BTS_CONTACT_GROUPS 32
struct BtsContactImage
{
    int exists;      // the block holds contact data
    CK_ID target;    // the block's target when it was read
    float timeDelayStart, timeDelayEnd;
    int groupOutputCount;
    int active[BTS_CONTACT_GROUPS];
    int number[BTS_CONTACT_GROUPS];
};
struct BtsContactRecord
{
    unsigned char time[16];   // m_Time as it is held
    int index;
    CK_ID body;               // the record's physics object, by its entity
};

void BtsContactGet(CKBehavior *beh, BtsContactImage *out)
{
    memset(out, 0, sizeof(*out));
    PhysicsContactData *data = NULL;
    beh->GetLocalParameterValue(1, &data);
    if (!data)
        return;
    out->exists = 1;
    out->target = beh->GetTarget() ? beh->GetTarget()->GetID() : 0;
    out->timeDelayStart = data->m_TimeDelayStart;
    out->timeDelayEnd = data->m_TimeDelayEnd;
    out->groupOutputCount = data->m_GroupOutputCount;
    for (int i = 0; i < data->m_GroupOutputCount && i < BTS_CONTACT_GROUPS; ++i)
    {
        out->active[i] = data->m_GroupOutputs[i].active;
        out->number[i] = data->m_GroupOutputs[i].number;
    }
}

// Data still attached to the target's live body keeps its listener and gets the values; otherwise the live data is
// cleared and made again as the block's callback makes it. False when the target has no body or too many groups.
bool BtsContactSet(CKBehavior *beh, const BtsContactImage *in)
{
    CKIpionManager *man = CKIpionManager::GetManager(beh->GetCKContext());
    if (!man || in->groupOutputCount > BTS_CONTACT_GROUPS)
        return false;
    PhysicsContactData *data = NULL;
    beh->GetLocalParameterValue(1, &data);
    CK3dEntity *ent = (CK3dEntity *)beh->GetTarget();
    PhysicsObject *po = NULL;
    if (ent)
    {
        PhysicsObjectTable::Iterator it = man->m_PhysicsObjects.Find(ent->GetID());
        if (it != man->m_PhysicsObjects.End())
            po = &*it;
    }
    if (data && (!in->exists || !po || po->m_ContactData != data || data->m_GroupOutputCount != in->groupOutputCount))
    {
        ClearPhysicsContactData(beh, man, data);
        data = NULL;
    }
    if (!in->exists)
        return true;
    if (!po || !po->m_RealObject || (ent ? ent->GetID() : 0) != in->target)
        return false;
    if (!data)
    {
        if (po->m_ContactData)
            return false;   // another block's data on this body
        data = new PhysicsContactData(in->timeDelayStart, in->timeDelayEnd, in->groupOutputCount,
                                      man->GetContactManager(), beh, po);
        po->m_ContactData = data;
        data->m_Listener = new PhysicsContactListener(po->m_RealObject, man);
        beh->SetLocalParameterValue(1, &data);
    }
    data->m_TimeDelayStart = in->timeDelayStart;
    data->m_TimeDelayEnd = in->timeDelayEnd;
    for (int i = 0; i < in->groupOutputCount; ++i)
    {
        data->m_GroupOutputs[i].active = in->active[i];
        data->m_GroupOutputs[i].number = in->number[i];
    }
    return true;
}

static CK_ID BtsBodyOf(CKIpionManager *man, PhysicsObject *po)
{
    for (PhysicsObjectTable::Iterator it = man->m_PhysicsObjects.Begin(); it != man->m_PhysicsObjects.End(); ++it)
        if (&*it == po)
            return it.GetKey();
    return 0;
}

// The contact manager's records in their order (count returned; out holds at most max).
int BtsContactRecordsGet(CKContext *context, BtsContactRecord *out, int max)
{
    CKIpionManager *man = CKIpionManager::GetManager(context);
    PhysicsContactManager *cm = man ? man->GetContactManager() : NULL;
    if (!cm)
        return 0;
    const int n = cm->GetRecordCount();
    for (int i = 0; i < n && i < max; ++i)
    {
        PhysicsContactRecord *r = cm->GetRecord(i);
        memset(&out[i], 0, sizeof(out[i]));
        memcpy(out[i].time, &r->m_Time, sizeof(r->m_Time) < sizeof(out[i].time) ? sizeof(r->m_Time) : sizeof(out[i].time));
        out[i].index = r->m_Index;
        out[i].body = BtsBodyOf(man, r->m_PhysicsObject);
    }
    return n;
}

// Every record removed and the given ones added in order (false when a record's body has no physics object).
bool BtsContactRecordsSet(CKContext *context, const BtsContactRecord *in, int count)
{
    CKIpionManager *man = CKIpionManager::GetManager(context);
    PhysicsContactManager *cm = man ? man->GetContactManager() : NULL;
    if (!cm)
        return count == 0;
    while (cm->GetRecordCount() > 0)
        cm->RemoveRecord(cm->GetRecordCount() - 1);
    for (int i = 0; i < count; ++i)
    {
        PhysicsObjectTable::Iterator it = man->m_PhysicsObjects.Find(in[i].body);
        if (it == man->m_PhysicsObjects.End())
            return false;
        IVP_Time time;
        memcpy(&time, in[i].time, sizeof(time));
        cm->m_Records.add(new PhysicsContactRecord(time, in[i].index, &*it));
    }
    return true;
}
