#pragma once

#if __has_include(<reck2/CKSnapshotManager.h>)
#define PHYSICS_WORLD_SNAPSHOTS 1
#include "../CKIpionManager.h"
#include <reck2/CKSnapshotManager.h>
#include "Joint.h"

#include <set>
#include <vector>

namespace physics_rt {

// The same field order for bounded writes, dry reads and restore.
struct Stream {
    CKSnapshotWriter* writer;
    CKSnapshotReader* reader;

    bool bytes(void* p, size_t size) {
        if (size > UINT32_MAX) return false;
        auto n = static_cast<CKDWORD>(size);
        return writer ? writer->Write(p, n) != FALSE : reader->Read(p, n) != FALSE;
    }
    template<class T> bool field(T& value) { return bytes(&value, sizeof(value)); }
    template<class T, class... Rest> bool fields(T& value, Rest&... rest) {
        return field(value) && (field(rest) && ...);
    }
    template<class T> bool array(std::vector<T>& elements) {
        uint32_t n = static_cast<uint32_t>(elements.size());
        if (!field(n)) return false;
        if (reader) {
            if (n > reader->Remaining() / sizeof(T)) return false;
            elements.resize(n);
        }
        return bytes(elements.data(), n * sizeof(T));
    }
    bool text(std::string& s) {
        uint32_t n = static_cast<uint32_t>(s.size());
        if (!field(n)) return false;
        if (reader) {
            if (n > reader->Remaining()) return false;
            s.resize(n);
        }
        return bytes(s.data(), n);
    }
};

struct Recipe {
    uint64_t life = 0;
    VxMatrix matrix;
    std::vector<CK_ID> convex, concave;
    std::vector<VxVector> centers;
    std::vector<float> radii;
    float radius, mass, linear, angular, friction, elasticity;
    CKBOOL fixed, frozen, collision, automatic;
    VxVector center;
    std::string name, surface, group;
    bool transfer(Stream stream);
};

struct Surface {
    std::string name;
    std::vector<uint8_t> bytes;
};

struct Controllers;
bool owns_controller(CKParameter* p);
bool capture_controllers(CKIpionManager& manager, Stream stream, std::string& error);
bool check_controllers(CKIpionManager& manager, Stream stream, const std::map<CK_ID, Recipe>& bodies,
                       std::string& error);
bool load_controllers(CKIpionManager& manager, Stream stream, const std::set<CK_ID>& removed,
                      const std::function<bool()>& bodies, std::string& error);

} // namespace physics_rt

class PhysicsWorldState final : public CKSnapshotSupport {
public:
    explicit PhysicsWorldState(CKIpionManager& manager) : manager_(manager) {}
    void Created(const CKIpionManager::PhysicsCreateParams& p);
    void Removed(CK_ID id) { live_.erase(id); }
    void AddedSurface(const char* name) { surfaces_.try_emplace(name); }
    void Clear();
    CKBOOL Owns(CKParameter* p) const override { return physics_rt::owns_controller(p); }
    CKSTRING Save(CKSnapshotWriter& out) const override;
    CKSTRING Check(CKSnapshotReader& in) const override;
    CKSTRING Load(CKSnapshotReader& in) override;

private:
    CKIpionManager& manager_;
    uint64_t environment_ = 0; // never rewound
    uint64_t generation_ = 0;
    std::map<CK_ID, physics_rt::Recipe> live_;
    // Compact geometry is immutable and shared for this level. The index
    // is a reference to a particular version, never just a surface name.
    mutable std::map<std::string, std::vector<uint32_t>> surfaces_;
    mutable std::vector<physics_rt::Surface> pool_;
    mutable std::string error_;

    CKSTRING read(CKSnapshotReader& in, bool apply);
    bool create(CK_ID id, physics_rt::Recipe& recipe);
};
#else
#define PHYSICS_WORLD_SNAPSHOTS 0
#endif
