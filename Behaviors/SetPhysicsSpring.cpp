/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
//
//		          Set Physics Spring
//
/////////////////////////////////////////////////////
/////////////////////////////////////////////////////
#include "PhysicsSDK.h"

#include "CKIpionManager.h"

CKObjectDeclaration *FillBehaviorSetPhysicsSpringDecl();
CKERROR CreateSetPhysicsSpringProto(CKBehaviorPrototype **pproto);
int SetPhysicsSpring(const CKBehaviorContext &behcontext);
CKERROR SetPhysicsSpringCallBack(const CKBehaviorContext &behcontext);

CKObjectDeclaration *FillBehaviorSetPhysicsSpringDecl()
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration("Set Physics Spring");
    od->SetDescription("Set a Physics Springs...");
    od->SetCategory("Physics");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(CKGUID(0x24a06a3a, 0x7100fce));
    od->SetAuthorGuid(TERRATOOLS_GUID);
    od->SetAuthorName("Terratools");
    od->SetVersion(0x00010001);
    od->SetCreationFunction(CreateSetPhysicsSpringProto);
    od->SetCompatibleClassId(CKCID_3DENTITY);
    od->NeedManager(TT_PHYSICS_MANAGER_GUID);
    return od;
}

CKERROR CreateSetPhysicsSpringProto(CKBehaviorPrototype **pproto)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype("Set Physics Spring");
    if (!proto)
        return CKERR_OUTOFMEMORY;

    proto->DeclareInput("Create");
    proto->DeclareInput("Shutdown");

    proto->DeclareOutput("Out1");
    proto->DeclareOutput("Out2");

    proto->DeclareInParameter("Object2", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Position 1", CKPGUID_VECTOR, "0,0,0");
    proto->DeclareInParameter("Referential 1", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Position 2", CKPGUID_VECTOR, "0,0,0");
    proto->DeclareInParameter("Referential 2", CKPGUID_3DENTITY);
    proto->DeclareInParameter("Length", CKPGUID_FLOAT, "1");
    proto->DeclareInParameter("Constant", CKPGUID_FLOAT, "1");
    proto->DeclareInParameter("Linear Dampening", CKPGUID_FLOAT, "0.1");
    proto->DeclareInParameter("Global Dampening", CKPGUID_FLOAT, "0.1");

    proto->DeclareLocalParameter("IVP_Handle", CKPGUID_POINTER);

    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(SetPhysicsSpring);

    proto->SetBehaviorFlags(CKBEHAVIOR_TARGETABLE);
    proto->SetBehaviorCallbackFct(SetPhysicsSpringCallBack);

    *pproto = proto;
    return CK_OK;
}

#define OBJECT2 0
#define POSITION1 1
#define REFERENTIAL1 2
#define POSITION2 3
#define REFERENTIAL2 4
#define LENGTH 5
#define CONSTANT 6
#define LINEAR_DAMPENING 7
#define GLOBAL_DAMPENING 8

class PhysicsSpringCall : public PhysicsCallback
{
public:
    PhysicsSpringCall(CKIpionManager *man, CKBehavior *beh) : PhysicsCallback(man, beh, 2) {}

    virtual int Execute()
    {
        CKBehavior *beh = GetBehavior();
        if (!beh)
            return 1;

        CK3dEntity *ent = (CK3dEntity *)beh->GetTarget();
        if (!ent)
            return 1;

        CK3dEntity *object2 = (CK3dEntity *)beh->GetInputParameterObject(OBJECT2);
        if (!object2)
            return 0;

        PhysicsObject *poR = m_IpionManager->GetPhysicsObject(ent, TRUE);
        if (!poR)
            return 0;

        IVP_Real_Object *objR = poR->m_RealObject;

        PhysicsObject *poA = m_IpionManager->GetPhysicsObject(object2, TRUE);
        if (!poA)
            return 0;

        IVP_Real_Object *objA = poA->m_RealObject;

        VxVector position1;
        beh->GetInputParameterValue(POSITION1, &position1);

        CK3dEntity *referential1 = (CK3dEntity *)beh->GetInputParameterObject(REFERENTIAL1);

        VxVector position2;
        beh->GetInputParameterValue(POSITION2, &position2);

        CK3dEntity *referential2 = (CK3dEntity *)beh->GetInputParameterObject(REFERENTIAL2);

        float length = 1.0f;
        beh->GetInputParameterValue(LENGTH, &length);

        float constant = 1.0f;
        beh->GetInputParameterValue(CONSTANT, &constant);

        float linearDampening = 0.1f;
        beh->GetInputParameterValue(LINEAR_DAMPENING, &linearDampening);

        float globalDampening = 0.1f;
        beh->GetInputParameterValue(GLOBAL_DAMPENING, &globalDampening);

        IVP_Template_Spring tmpl;
        tmpl.spring_constant = constant;
        tmpl.spring_values_are_relative = IVP_FALSE;
        tmpl.spring_force_only_on_stretch = IVP_FALSE;
        tmpl.spring_damp = linearDampening;
        tmpl.spring_len = length;
        tmpl.rel_pos_damp = globalDampening;

        VxVector pos1;
        if (referential1)
            referential1->Transform(&pos1, &position1);
        else
            pos1 = position1;

        IVP_U_Point anchorPos1(pos1.x, pos1.y, pos1.z);

        IVP_Template_Anchor anchor1;
        anchor1.set_anchor_position_ws(objR, &anchorPos1);

        VxVector pos2;
        if (referential2)
            referential2->Transform(&pos2, &position2);
        else
            pos2 = position2;

        IVP_U_Point anchorPos2(pos2.x, pos2.y, pos2.z);

        IVP_Template_Anchor anchor2;
        anchor2.set_anchor_position_ws(objA, &anchorPos2);

        tmpl.anchors[0] = &anchor1;
        tmpl.anchors[1] = &anchor2;

        IVP_Actuator_Spring *spring = m_IpionManager->CreateSpring(&tmpl);
        beh->SetLocalParameterValue(0, &spring);

        return 1;
    }
};

PhysicsCallback *BmmoMakeCallback_Spring(CKIpionManager *man, CKBehavior *beh)
{
    return new PhysicsSpringCall(man, beh);
}

int SetPhysicsSpring(const CKBehaviorContext &behcontext)
{
    CKBehavior *beh = behcontext.Behavior;
    CKContext *context = behcontext.Context;

    CKIpionManager *callbackManager = CKIpionManager::GetManager(context);
    if (callbackManager && (beh->IsInputActive(0) || beh->IsInputActive(1)))
        callbackManager->ClearBehaviorCallbacks(beh->GetID());

    IVP_Actuator_Spring *spring = NULL;
    beh->GetLocalParameterValue(0, &spring);

    if (beh->IsInputActive(0))
    {
        if (!spring)
        {
            CK3dEntity *ent = (CK3dEntity *)beh->GetTarget();
            if (!ent)
                return CKBR_OWNERERROR;

            CKIpionManager *man = CKIpionManager::GetManager(context);
            if (!man || !man->GetEnvironment() || !man->m_PreSimulateCallbacks)
                return CKBR_GENERICERROR;

            PhysicsSpringCall *cb = new PhysicsSpringCall(man, beh);
            man->m_PreSimulateCallbacks->Process(cb);
        }

        beh->ActivateInput(0, FALSE);
        beh->ActivateOutput(0, TRUE);
    }
    else
    {
        if (spring)
        {
            delete spring;
            spring = NULL;
            beh->SetLocalParameterValue(0, &spring);
        }

        beh->ActivateInput(1, FALSE);
        beh->ActivateOutput(1, TRUE);
    }

    return CKBR_OK;
}

CKERROR SetPhysicsSpringCallBack(const CKBehaviorContext &behcontext)
{
    if (behcontext.CallbackMessage == CKM_BEHAVIORRESET ||
        behcontext.CallbackMessage == CKM_BEHAVIORDELETE ||
        behcontext.CallbackMessage == CKM_BEHAVIORDETACH)
    {
        CKBehavior *beh = behcontext.Behavior;
        IVP_Actuator_Spring *spring = NULL;
        beh->GetLocalParameterValue(0, &spring);

        CKIpionManager *man = CKIpionManager::GetManager(behcontext.Context);
        if (spring && man && man->GetEnvironment())
            delete spring;

        spring = NULL;
        beh->SetLocalParameterValue(0, &spring);
    }

    return CKBR_OK;
}

#include "ivp_anchor.hxx"

// Ballance TAS Studio savestates (common patch 0009): the block's spring as plain values, so a restore can make it
// again on its bodies (BtsSpringRelease, then BtsSpringMake once the bodies exist). The anchors are kept in object and
// core space and written back raw: a spring made from world coordinates would round them.
struct BtsSpringImage
{
    int exists;            // 1: the block holds a spring
    CK_ID body[2];         // the anchors' entities: the block's target and its Object2
    float objectPos[2][3]; // each anchor in its object's space
    float corePos[2][3];   // and in its core's space
    float length, constant, damp, relPosDamp;
    int onlyStretch;
};

// The block's two entities, when both have a body now.
static bool BtsSpringBodies(CKBehavior *beh, CKIpionManager *man, PhysicsObject **po)
{
    CK3dEntity *ent[2] = {(CK3dEntity *)beh->GetTarget(), (CK3dEntity *)beh->GetInputParameterObject(OBJECT2)};
    for (int i = 0; i < 2; ++i)
    {
        po[i] = (man && ent[i]) ? man->GetPhysicsObject(ent[i], FALSE) : NULL;
        if (!po[i] || !po[i]->m_RealObject)
            return false;
    }
    return true;
}

void BtsSpringGet(CKBehavior *beh, BtsSpringImage *out)
{
    memset(out, 0, sizeof(*out));
    IVP_Actuator_Spring *spring = NULL;
    beh->GetLocalParameterValue(0, &spring);
    if (!spring)
        return;
    CKIpionManager *man = CKIpionManager::GetManager(beh->GetCKContext());
    PhysicsObject *po[2];
    out->exists = 1;
    // A spring whose body is gone went with it (IVP deletes an object's actuators): only its address is left.
    if (!BtsSpringBodies(beh, man, po))
    {
        out->exists = -1;
        return;
    }
    CK3dEntity *ent[2] = {(CK3dEntity *)beh->GetTarget(), (CK3dEntity *)beh->GetInputParameterObject(OBJECT2)};
    for (int i = 0; i < 2; ++i)
    {
        IVP_Anchor *a = spring->get_actuator_anchor(i);
        out->body[i] = ent[i]->GetID();
        for (int k = 0; k < 3; ++k)
        {
            out->objectPos[i][k] = a->object_pos.k[k];
            out->corePos[i][k] = a->core_pos.k[k];
        }
    }
    out->length = spring->get_spring_length_zero_force();
    out->constant = spring->get_constant();
    out->damp = spring->get_damp_factor();
    out->relPosDamp = spring->get_rel_pos_damp();
    out->onlyStretch = spring->get_only_stretch() ? 1 : 0;
}

// Lets the block's spring go, as its reset does, without touching a spring its body took with it.
void BtsSpringRelease(CKBehavior *beh)
{
    IVP_Actuator_Spring *spring = NULL;
    beh->GetLocalParameterValue(0, &spring);
    CKIpionManager *man = CKIpionManager::GetManager(beh->GetCKContext());
    PhysicsObject *po[2];
    if (spring && man && man->GetEnvironment() && BtsSpringBodies(beh, man, po))
        delete spring;
    spring = NULL;
    beh->SetLocalParameterValue(0, &spring);
}

// Makes the spring of an image on the block's bodies (the block holds none). False when a body is missing.
bool BtsSpringMake(CKBehavior *beh, const BtsSpringImage *in)
{
    BtsSpringRelease(beh);
    if (in->exists != 1)
        return in->exists == 0;
    CKIpionManager *man = CKIpionManager::GetManager(beh->GetCKContext());
    PhysicsObject *po[2];
    if (!man || !man->GetEnvironment() || !BtsSpringBodies(beh, man, po))
        return false;
    if (((CK3dEntity *)beh->GetTarget())->GetID() != in->body[0] ||
        ((CK3dEntity *)beh->GetInputParameterObject(OBJECT2))->GetID() != in->body[1])
        return false;
    IVP_Template_Spring tmpl;
    tmpl.spring_constant = in->constant;
    tmpl.spring_values_are_relative = IVP_FALSE;
    tmpl.spring_force_only_on_stretch = in->onlyStretch ? IVP_TRUE : IVP_FALSE;
    tmpl.spring_damp = in->damp;
    tmpl.spring_len = in->length;
    tmpl.rel_pos_damp = in->relPosDamp;
    IVP_Template_Anchor anchor[2];
    for (int i = 0; i < 2; ++i)
    {
        IVP_U_Float_Point os(in->objectPos[i][0], in->objectPos[i][1], in->objectPos[i][2]);
        anchor[i].set_anchor_position_os(po[i]->m_RealObject, &os);
        tmpl.anchors[i] = &anchor[i];
    }
    IVP_Actuator_Spring *spring = man->CreateSpring(&tmpl);
    if (!spring)
        return false;
    for (int i = 0; i < 2; ++i)
    {
        IVP_Anchor *a = spring->get_actuator_anchor(i);
        for (int k = 0; k < 3; ++k)
        {
            a->object_pos.k[k] = in->objectPos[i][k];
            a->core_pos.k[k] = in->corePos[i][k];
        }
    }
    beh->SetLocalParameterValue(0, &spring);
    return true;
}
