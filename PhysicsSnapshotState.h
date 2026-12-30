#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

class IVP_Real_Object;

namespace physics_rt {

// Strict rejects a missing object or unresolved reference. With KeepUnknown,
// bodies outside the record retain their collision data. Otherwise the host
// must handle the bodies reported in unknown_bodies before stepping.
constexpr uint32_t SnapshotStrict = 1u;
constexpr uint32_t SnapshotKeepUnknown = 2u;

// Explicit transfer to a different environment. Resolve repeated names by
// occurrence after renaming. An exclusion starting with '=' matches exactly.
// The receiving host owns its callback queue and entity lifetimes.
struct SnapshotRemap {
    std::vector<std::pair<std::string, std::string>> renames;
    std::vector<std::string> excluded_prefixes;
};

struct SnapshotReport {
    uint32_t objects = 0, cores = 0, collisions = 0, contacts = 0, systems = 0;
    uint32_t units = 0, events = 0, hull_entries = 0, skipped = 0;
    uint32_t excluded = 0, renamed = 0;
    std::vector<std::string> unknown_bodies;
    std::vector<std::string> contacts_dropped;
    std::vector<std::string> warnings;
};

// Optional filter state in format 3. The filter controls the meaning of each
// transition. The manager restores these flags before rebuilding collisions.
struct CollisionGroupState {
    uint8_t seen = 0, present = 0, solid = 0, marked = 0;
};
using CollisionGroups = std::map<std::string, CollisionGroupState>;
using ControllerAlias = std::function<bool(const char*, std::string&)>;

struct SnapshotHints {
    size_t bytes = 0, collisions = 0, contacts = 0, units = 0, nodes = 0, systems = 0;
};

// These functions inspect trusted snapshot buffers without a live manager.
// CheckSnapshotBytes checks framing. Use the manager to check a live world.
bool CheckSnapshotBytes(const uint8_t* data, size_t size, std::string& error);
bool ReadSnapshotGlobals(const uint8_t* data, size_t size, float& factor, float gravity[3], std::string& error);
void ClearSnapshotIdentity(std::vector<uint8_t>& blob);
uint64_t HashSnapshot(const uint8_t* data, size_t size);
std::string DescribeSnapshot(const uint8_t* data, size_t size);
std::string DiffSnapshot(const uint8_t* a, size_t a_size, const uint8_t* b, size_t b_size,
                         bool ignore_ov = false, int max_differences = 1, bool ignore_order = false);

// Separate differences in the selected external controller lists from all
// other differences. The caller decides which names may be set aside.
struct SnapshotController {
    uint8_t kind = 0;       // 0 for a friction handle, 1 for an external controller
    int32_t system = -1;
    uint8_t part = 0;
    int32_t priority = 0;
    std::string name;
};

using SameController = bool (*)(const SnapshotController&, const SnapshotController&);
using ControllerDelta = bool(const std::vector<SnapshotController>&, const std::vector<SnapshotController>&,
                             SameController, std::vector<std::string>& only_a, std::vector<std::string>& only_b,
                             const std::vector<std::string>* allowed);
struct SnapshotDifference {
    std::string where, named, residual;
    int named_cores = 0;
};
SnapshotDifference DiffSnapshotControllers(const uint8_t* a, size_t a_size, const uint8_t* b, size_t b_size,
                                           const std::vector<std::string>& cores, const std::vector<std::string>& names,
                                           ControllerDelta& delta, bool ignore_ov = false, int max_differences = 1, bool ignore_order = false);
std::string DescribeHullBookkeeping(IVP_Real_Object* object);

} // namespace physics_rt
