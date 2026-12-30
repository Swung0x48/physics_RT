#include "PhysicsSDK.h"
#include "CKIpionManager.h"

#include <cstring>

static CKObjectDeclaration *SnapshotDeclaration(CKSTRING name, CKSTRING description, CKGUID guid,
                                                CKDLL_CREATEPROTOFUNCTION create)
{
    CKObjectDeclaration *od = CreateCKObjectDeclaration(name);
    od->SetDescription(description);
    od->SetCategory("Physics");
    od->SetType(CKDLL_BEHAVIORPROTOTYPE);
    od->SetGuid(guid);
    od->SetAuthorGuid(TERRATOOLS_GUID);
    od->SetAuthorName("Terratools");
    od->SetVersion(0x00010000);
    od->SetCreationFunction(create);
    od->SetCompatibleClassId(CKCID_BEOBJECT);
    od->NeedManager(TT_PHYSICS_MANAGER_GUID);
    return od;
}

static int PhysicsSnapshotFree(const CKBehaviorContext &ctx)
{
    CKBehavior *beh = ctx.Behavior;
    beh->ActivateInput(0, FALSE);
    int slot = 0;
    beh->GetInputParameterValue(0, &slot);
    if (CKIpionManager *man = CKIpionManager::GetManager(ctx.Context))
        man->FreeSnapshot(slot);
    beh->ActivateOutput(0);
    return CKBR_OK;
}

static int RunSnapshot(const CKBehaviorContext &ctx, bool save)
{
    CKBehavior *beh = ctx.Behavior;
    beh->ActivateInput(0, FALSE);
    int slot = 0;
    beh->GetInputParameterValue(0, &slot);
    CKIpionManager *man = CKIpionManager::GetManager(ctx.Context);
    char reason[512] = "No physics manager is available.";
    int result = 0;
    if (man)
        result = save ? man->SaveSnapshot(slot, reason, sizeof(reason)) : man->LoadSnapshot(slot, reason, sizeof(reason));
    if (save)
        beh->SetOutputParameterValue(0, &result);
    beh->SetOutputParameterValue(save ? 1 : 0, reason, (int)std::strlen(reason) + 1);
    beh->ActivateOutput(result ? 0 : 1);
    return CKBR_OK;
}

static int PhysicsSnapshotSave(const CKBehaviorContext &ctx) { return RunSnapshot(ctx, true); }
static int PhysicsSnapshotLoad(const CKBehaviorContext &ctx) { return RunSnapshot(ctx, false); }

static CKERROR SnapshotPrototype(CKBehaviorPrototype **pproto, CKSTRING name, CKBEHAVIORFCT function)
{
    CKBehaviorPrototype *proto = CreateCKBehaviorPrototype(name);
    if (!proto)
        return CKERR_OUTOFMEMORY;
    proto->DeclareInput("In");
    proto->DeclareOutput("Out");
    proto->DeclareInParameter("Slot", CKPGUID_INT, "0");
    if (function != PhysicsSnapshotFree)
    {
        proto->DeclareOutput("Failed");
        if (function == PhysicsSnapshotSave)
            proto->DeclareOutParameter("Bytes", CKPGUID_INT);
        proto->DeclareOutParameter("Reason", CKPGUID_STRING);
    }
    proto->SetFlags(CK_BEHAVIORPROTOTYPE_NORMAL);
    proto->SetFunction(function);
    *pproto = proto;
    return CK_OK;
}

static CKERROR CreatePhysicsSnapshotSaveProto(CKBehaviorPrototype **pproto)
{
    return SnapshotPrototype(pproto, "TT Physics Snapshot Save", PhysicsSnapshotSave);
}

CKObjectDeclaration *FillBehaviorPhysicsSnapshotSaveDecl()
{
    return SnapshotDeclaration("TT Physics Snapshot Save", "Save physics in a slot. Scripts are not saved or restored.",
                               CKGUID(0x63b7c41d, 0x2e57af98), CreatePhysicsSnapshotSaveProto);
}

static CKERROR CreatePhysicsSnapshotLoadProto(CKBehaviorPrototype **pproto)
{
    return SnapshotPrototype(pproto, "TT Physics Snapshot Load", PhysicsSnapshotLoad);
}

CKObjectDeclaration *FillBehaviorPhysicsSnapshotLoadDecl()
{
    return SnapshotDeclaration("TT Physics Snapshot Load", "Restore physics from a slot. Scripts keep running where they are.",
                               CKGUID(0x5d9ab843, 0x77130ec6), CreatePhysicsSnapshotLoadProto);
}

static CKERROR CreatePhysicsSnapshotFreeProto(CKBehaviorPrototype **pproto)
{
    return SnapshotPrototype(pproto, "TT Physics Snapshot Free", PhysicsSnapshotFree);
}

CKObjectDeclaration *FillBehaviorPhysicsSnapshotFreeDecl()
{
    return SnapshotDeclaration("TT Physics Snapshot Free", "Free a physics slot. This does not restore scripts.",
                               CKGUID(0x3a5486bc, 0x09cd62ef), CreatePhysicsSnapshotFreeProto);
}
