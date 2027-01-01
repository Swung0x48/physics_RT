#pragma once

#include "CKAll.h"

class CKIpionManager;

extern "C" int GetPhysicsForce(CKBehavior*, int*, double[3], double[3]);
extern "C" int SetPhysicsForce(CKBehavior*, int, const double[3], const double[3]);
extern "C" void* MakePhysicsCallback(CKIpionManager*, CKBehavior*);
extern "C" int InsertPhysicsCallback(CKIpionManager*, int, int, void*);
extern "C" void* DetachPhysicsCallback(CKIpionManager*, int, int);
extern "C" void FreePhysicsCallback(void*);

bool PhysicsForceBody(CKIpionManager&, CKBehavior*, CK_ID&);

struct PhysicsCollisionListenerState {
    int exists;
    CK_ID body;
    unsigned char time[16];
    float sleepAfterwards, minSpeed, maxSpeed;
    int collisionID;
};
void GetPhysicsCollisionListener(CKBehavior *beh, PhysicsCollisionListenerState *out);

// Output groups and their last contact records.
#define PHYSICS_CONTACT_GROUPS 32
struct PhysicsContactState {
    int exists;
    CK_ID target;
    float timeDelayStart, timeDelayEnd;
    int groupOutputCount;
    int active[PHYSICS_CONTACT_GROUPS];
    int number[PHYSICS_CONTACT_GROUPS];
};
struct PhysicsContactRecordState {
    unsigned char time[16];
    int index;
    CK_ID body;
};
void GetPhysicsContact(CKBehavior *beh, PhysicsContactState *out);
int GetPhysicsContactRecords(CKContext *context, PhysicsContactRecordState *out, int max);

// A spring needs both object-relative and core-relative anchors.
struct PhysicsSpringState {
    int exists;   // 1 a spring, 0 none, -1 an address whose spring went with its body
    CK_ID body[2];
    float objectPos[2][3];
    float corePos[2][3];
    float length, constant, damp, relPosDamp;
    int onlyStretch;
};
void GetPhysicsSpring(CKBehavior *beh, PhysicsSpringState *out);
