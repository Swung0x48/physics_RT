#pragma once

#if __has_include(<reck2/CKSnapshotManager.h>)
#define PHYSICS_WORLD_SNAPSHOTS 1
#include "../CKIpionManager.h"
#include <reck2/CKSnapshotManager.h>

#include <vector>

// Snapshots of a world for that same world: the bytes of its region with the little outside that points into it. Put
// back at the same addresses they are the solver as it was, contacts, pairs and queues included. Another world takes
// CaptureSnapshot's record instead.
class PhysicsWorldState final : public CKSnapshotSupport {
public:
    explicit PhysicsWorldState(CKIpionManager& manager) : manager_(manager) {}
    ~PhysicsWorldState() { Clear(); }
    // The environment ends, and with it every snapshot.
    void Clear();

    // Every call that puts a surface under a name or takes one away says so. A surface that a snapshot knows lives on
    // here without its name. If it comes again under that name it takes the place of the new one.
    void AddedSurface(const char* name, IVP_SurfaceManager*& manager, IVP_Compact_Surface*& shape);
    bool RemovedSurface(IVP_SurfaceManager* manager);  // whether it stays here

    CKBOOL Owns(CKParameter* p) const override;
    CKSTRING Save(CKSnapshotWriter& out) const override;
    CKSTRING Check(CKSnapshotReader& in) const override;
    CKSTRING Load(CKSnapshotReader& in) override;
    CKBOOL SameState(CKSnapshotReader& a, CKSnapshotReader& b) override;

private:
    struct Surface {
        uint32_t id;
        std::string name;
        IVP_SurfaceManager* manager;
        IVP_Compact_Surface* shape;
        bool live, known;
    };
    // A block that keeps a pointer into the region.
    struct Handle {
        CK_ID block;
        CKParameter* slot;
    };
    struct Record;

    CKIpionManager& manager_;
    uint64_t environment_ = 1;  // never rewound
    uint32_t last_surface_ = 0;
    mutable std::vector<Surface> surfaces_;
    mutable std::vector<Handle> handles_;
    mutable CKQWORD handles_version_ = 0;  // the GetBehaviorVersion of handles_

    void find_handles(CKQWORD version) const;
    CKSTRING busy() const;
    CKSTRING check(CKSnapshotReader& in, Record& record) const;
    void put(CKSnapshotReader& in, const Record& record);
    bool describe(std::vector<uint8_t>& out) const;
};
#else
#define PHYSICS_WORLD_SNAPSHOTS 0
#endif
