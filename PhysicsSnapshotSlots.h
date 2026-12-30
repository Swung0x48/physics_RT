#ifndef PHYSICS_RT_PHYSICSSNAPSHOTSLOTS_H
#define PHYSICS_RT_PHYSICSSNAPSHOTSLOTS_H

#include "PhysicsState.h"

// Version 1. Reason is an optional caller-owned string buffer, capacity
// includes the terminator. Save and take return a byte count, zero on error.
// Take copies without consuming the slot. Pass null data to query its size.
struct PhysicsRTSnapshotApi
{
    unsigned int size;
    unsigned int version;
    int (PHYSICS_RT_CALL *save)(void *manager, int slot, char *reason, int capacity);
    int (PHYSICS_RT_CALL *check)(void *manager, int slot, char *reason, int capacity);
    int (PHYSICS_RT_CALL *load)(void *manager, int slot, char *reason, int capacity);
    void (PHYSICS_RT_CALL *free)(void *manager, int slot);
    int (PHYSICS_RT_CALL *take)(void *manager, int slot, unsigned char *data, int bytes, char *reason, int capacity);
    int (PHYSICS_RT_CALL *put)(void *manager, int slot, const unsigned char *data, int bytes, char *reason, int capacity);
};

typedef const PhysicsRTSnapshotApi *(PHYSICS_RT_CALL *PhysicsRTGetSnapshotApi)(unsigned int version);

extern "C" PHYSICS_RT_STATE_API const PhysicsRTSnapshotApi *PHYSICS_RT_CALL PhysicsRT_GetSnapshotApi(unsigned int version);

#endif
