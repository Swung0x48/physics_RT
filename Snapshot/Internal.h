#pragma once

#include "PhysicsSnapshotState.h"
#include "PhysicsCallback.h"
#include "Access.h"

#include <cstdint>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace physics_rt::savestate {

    constexpr uint32_t kMagic = 0x53565349u;     // "ISVS"
    // Version 3 adds the optional collision group table.
    constexpr uint32_t kFormatVersion = 3u;
    constexpr uint32_t kFormatVersionOldest = 2u;

    // ------------------------------------------------------------------
    // Records.  Every index is into the tables of the same world_record.
    // ------------------------------------------------------------------

    // Where a synapse sits on an object's surface.
    struct edge_ref {
        int32_t object = -1;    // objects[]
        int32_t offset = -1;    // byte offset of the IVP_Compact_Edge inside the object's compact surface; -1 = the balls' shared dummy ledge
        uint8_t status = 0;     // IVP_SYNAPSE_POLYGON_STATUS
    };

    // One controller in a core's controllers_of_core or a unit's
    // controller_cores, in list order.
    using controller_ref = SnapshotController;

    struct core_record {
        uint8_t movement_state = 0;        // IVP_Movement_Type
        uint8_t temporarily_unmovable = 0;
        uint8_t pinned = 0;
        uint8_t fast_piling = 0;           // fast_piling_allowed_flag (sticky, set by static_fr_oversized_matrix_panic)
        uint8_t in_revive_list = 0;        // is_in_wakeup_vec
        int16_t impacts_since_last_psi = 0;
        double time_of_last_psi = 0.0;     // per core: a frozen core's is its freeze or beam time
        float i_delta_time = 0.0f;
        float rot_speed_change[3] = {}, speed_change[3] = {}, rot_speed[3] = {}, speed[3] = {};
        double pos_last_psi[3] = {};
        float delta_psis[3] = {};
        double q_last[4] = {}, q_next[4] = {};        // x y z w
        double m_last_psi[12] = {};                   // m_world_f_core_last_psi verbatim: rows[0..2] (3 each) then vv
        float rotation_axis_ws[3] = {};
        float current_speed = 0.0f, abs_omega = 0.0f, max_surface_rot_speed = 0.0f;
        double calm_time[2] = {};
        float calm_quat[2][4] = {};
        float calm_position[2][3] = {};
        int32_t unit = -1;                 // units[]
        std::vector<controller_ref> controllers;      // controllers_of_core order
    };

    // One entry of an object's hull-manager min-list, in sorted order.
    struct hull_entry {
        uint8_t kind = 0;        // 0 = the object's own OV element, 1 = synapse `side` of collisions[collision] (a mindist's or a watcher's)
        int32_t collision = -1;
        uint8_t side = 0;
        float value = 0.0f;      // the min-list value (hull time)
    };

    struct object_record {
        std::string name;
        uint32_t entity_id = 0;        // CK_ID of the CK3dEntity (0 when unknown)
        uint8_t type = 0;              // IVP_OBJECT_TYPE (IVP_BALL / IVP_POLYGON)
        uint8_t movable = 0;           // !core->physical_unmoveable
        uint8_t movement_state = 0;    // flags.object_movement_state
        uint32_t surface_size = 0;     // compact surface bytes (0 for a ball): validates edge offsets
        core_record core;              // the core's state; for a static core only movement_state, unit and controllers are meaningful
        // hull manager
        double last_vpsi_time = 0.0;
        float gradient = 0.0f, center_gradient = 0.0f;
        float hull_value_last_vpsi = 0.0f, hull_center_value_last_vpsi = 0.0f, hull_value_next_psi = 0.0f;
        int32_t time_of_next_reset = 0;
        std::vector<hull_entry> hull;
        // overlap element
        uint8_t has_ov = 0;
        uint8_t ov_in_hull = 0;        // ov_element->hull_manager != NULL (its entry is in `hull`)
        float ov_center[3] = {};
        float ov_radius = 0.0f;
        int32_t ov_node = -1;          // ov_nodes[]
        std::vector<int32_t> ov_collisions;   // root collisions in collision_fvector order
        // per-object intrusive lists, in list order
        std::vector<int32_t> exact_synapses;     // encoded (collision << 1) | side
        std::vector<int32_t> invalid_synapses;   // encoded (collision << 1) | side
        std::vector<int32_t> friction_synapses;  // encoded (contact << 1) | side
        // the CK entity's world matrix (physics_RT side), when the entity exists
        uint8_t has_entity_matrix = 0;
        float entity_matrix[16] = {};
    };

    struct collision_record {
        uint8_t kind = 0;                 // 0 = IVP_Mindist, 1 = IVP_Mindist_Recursive, 2 = IVP_OO_Watcher
        int32_t parent = -1;              // collisions[] (a watcher or a recursive mindist), -1 = root (delegator = the environment's root delegator)
        int32_t objects[2] = {-1, -1};    // the pair, as get_objects() reports it (a watcher's synapse order; a mindist's synapse[0]/[1])
        // mindists (kind 0 and 1)
        edge_ref synapse[2];
        uint8_t coll_type = 0, sort_flag = 0, phantom_set = 0, function = 0, recalc_result = 0, disable_halfspace = 0;
        uint8_t status = 0;               // IVP_MINIMAL_DIST_STATUS
        uint8_t selector = 0, counter = 0;
        uint8_t recalc_fresh = 0;         // recalc_time_stamp == current_time_code at capture
        float sum_extra_radius = 0.0f, len_numerator = 0.0f, contact_dot_diff_center = 0.0f;
        double sum_angular_hull_time = 0.0;
        float contact_plane[3] = {};
        uint8_t scheduled = 0;            // index != IVP_U_MINLIST_UNUSED
        float event_value = 0.0f;         // the time manager's element value (relative to base_time)
        // recursive (kind 1)
        int8_t recursive_status = -1;     // IVP_MINDIST_RECURSIVE_TYPES
        int32_t spawned_count = 0;
        // kind 1 and 2
        std::vector<int32_t> children;    // collisions[] in vector order
    };

    struct contact_record {
        edge_ref synapse[2];              // the contact point's synapse[0]/[1]
        int32_t system = -1;              // systems[]
        float gap = 0.0f, span[2] = {}, pressure = 0.0f, friction_factor = 0.0f, destroyed_energy = 0.0f;
        float inv_triangle_det = 0.0f, old_energy = 0.0f, inv_virt_mass = 0.0f;
        int32_t pull = 0;
        int16_t keeper = 0;
        uint8_t status = 0;               // IVP_CONTACT_POINT_BREAK_STATUS
        uint8_t two_friction = 0;
        double recalc_time = 0.0;         // last_time_of_recalc_friction_s_vals
        float contact_ws[3] = {}, normal_ws[3] = {};
    };

    struct pair_record {
        int32_t objects[2] = {-1, -1};    // the pair's cores, as objects[] of their first object
        int32_t next_ease = 0;
        double last_impact_time = 0.0;
        float anti_energy = 0.0f;
        std::vector<int32_t> dists;       // contacts[] in fr_dists order
    };

    struct friction_info_record {
        int32_t object = -1;              // the core (objects[] of its first object); static cores keep one per system
        std::vector<int32_t> springs;     // contacts[] in friction_springs order
    };

    struct friction_system_record {
        std::vector<int32_t> cores;           // cores_of_friction_system, as objects[]
        std::vector<int32_t> movable_cores;   // moveable_cores_of_friction_system
        std::vector<int32_t> dists;           // the intrusive list from first_friction_dist, in order
        std::vector<pair_record> pairs;       // fr_pairs_of_objs order
        std::vector<friction_info_record> infos;
        int16_t obj_number = 0, dist_number = 0, complex_not_necessary = 0;
        uint8_t union_find_necessary = 0, simulated = 0;
    };

    struct unit_record {
        std::vector<int32_t> cores;       // sim_unit_cores, as objects[]
        uint8_t movement_type = 0;        // IVP_Movement_Type
        uint8_t union_find_needed = 0, has_fast_objects = 0, just_slowed_down = 0;
        int16_t next_movement_check = 0;  // engine change #5
        uint8_t in_still_slot = 0;        // which manager list it is in
        std::vector<controller_ref> controllers;   // controller_cores order
    };

    struct event_record {
        int32_t collision = -1;           // collisions[] of a scheduled mindist, -1 = the PSI event
        float value = 0.0f;               // relative to base_time
    };

    // One node of the overlap tree.
    struct ov_node_record {
        int32_t x = 0, y = 0, z = 0, rasterlevel = 0, sizelevel = 0;
        int32_t parent = -1;              // ov_nodes[]
        std::vector<int32_t> children;    // ov_nodes[] in vector order
        std::vector<int32_t> elements;    // objects[] whose OV element sits in this node, in vector order
    };

    // One slot of the object cache ring.
    struct cache_slot_record {
        int32_t object = -1;              // objects[] (-1: free or an object the blob does not know)
        uint8_t fresh = 0;                // valid_until_time_code == current_time_code at capture
        double q[4] = {};                 // q_world_f_object x y z w
        double m[12] = {};                // m_world_f_object rows[0..2] then vv
        double core_pos[3] = {};
    };

    // A PreSimulate callback the manager holds (physics_RT side, compared, never rebuilt).
    struct callback_record {
        int32_t slot = 0;                 // m_Callbacks[slot]
        uint32_t behavior = 0;            // m_BehaviorID
        int32_t type = 0;                 // m_Type
    };

    // Format 3 stores collision filter flags sorted by group.
    struct spawn_ghost_group_record {
        std::string group;
        uint8_t seen = 0, present = 0, solid = 0, marked = 0;
    };

    struct world_record {
        // identity and clock
        uint64_t environment_id = 0;      // the IVP_Environment pointer, as an integer: a blob never applies to a rebuilt environment
        double current_time = 0.0, time_of_last_psi = 0.0, time_of_next_psi = 0.0, base_time = 0.0;
        float last_time = 0.0f;
        int32_t next_movement_check = 0;
        uint8_t env_state = 0;
        float gravity[3] = {};
        // the manager (physics_RT side)
        float delta_time_ms = 0.0f, physics_delta_time = 0.0f, time_factor = 0.0f;
        int32_t ivp_seed = 0;             // movement check seed
        int32_t random_state = 0;         // ball piece generator
        std::vector<int32_t> movable_objects;      // CKIpionManager::m_MovableObjects as objects[], in order (duplicates kept)
        std::vector<callback_record> callbacks;    // the PreSimulate queue, slot by slot in vector order
        // tables
        std::vector<object_record> objects;        // sorted by name
        std::vector<collision_record> collisions;  // roots in object order then fvector order, children after their parent
        std::vector<int32_t> exact_list;           // IVP_Mindist_Manager::exact_mindists, in list order
        std::vector<int32_t> invalid_list;         // IVP_Mindist_Manager::invalid_mindists
        std::vector<event_record> events;          // the time manager's queue in sorted order
        std::vector<contact_record> contacts;
        std::vector<friction_system_record> systems;
        std::vector<unit_record> units;            // slot-0 list order, then the still slot
        std::vector<int32_t> revive_list;          // objects[] of the cores in core_revive_list, in order
        std::vector<ov_node_record> ov_nodes;      // the overlap tree
        int32_t ov_root = -1;
        std::vector<cache_slot_record> cache_slots;   // the cache ring, slot by slot
        int32_t cache_reuse_index = 0;
        // An absent table clears the receiving filter state.
        uint8_t spawn_ghost_present = 0;
        std::vector<spawn_ghost_group_record> spawn_ghost;
    };

    // ------------------------------------------------------------------
    // Bytes.  Little-endian, fixed-width scalars, length-prefixed strings
    // and vectors; the reader refuses a wrong magic/version/size.
    // ------------------------------------------------------------------
    // Reserve using the previous record size and trim the buffer on finish.
    class writer {
    public:
        std::vector<uint8_t> bytes;   // the written bytes once finish() ran
        explicit writer(size_t reserve = 0) { bytes.resize(reserve < 4096 ? 4096 : reserve); }
        void u8(uint8_t v) { put(v); }
        void i8(int8_t v) { put(v); }
        void u16(uint16_t v) { put(v); }
        void i16(int16_t v) { put(v); }
        void u32(uint32_t v) { put(v); }
        void i32(int32_t v) { put(v); }
        void u64(uint64_t v) { put(v); }
        void f32(float v) { put(v); }
        void f64(double v) { put(v); }
        void str(const std::string& s) { u32(static_cast<uint32_t>(s.size())); raw(s.data(), s.size()); }
        void raw(const void* p, size_t n) {
            if (n > bytes.size() - used_) grow(n);
            if (n) std::memcpy(bytes.data() + used_, p, n);
            used_ += n;
        }
        size_t size() const { return used_; }
        void finish() { bytes.resize(used_); }

    private:
        template <class T> void put(T v) {
            if (sizeof(T) > bytes.size() - used_) grow(sizeof(T));
            std::memcpy(bytes.data() + used_, &v, sizeof(T));
            used_ += sizeof(T);
        }
        void grow(size_t n) {
            const size_t want = used_ + n;
            bytes.resize(want > 2 * bytes.size() ? want : 2 * bytes.size());
        }
        size_t used_ = 0;
    };

    class reader {
    public:
        reader(const uint8_t* d, size_t n) : data(d), size(n) {}
        const uint8_t* data;
        size_t size;
        size_t pos = 0;
        bool failed = false;
        bool ok() const { return !failed; }
        bool take(void* out, size_t n) {
            if (failed || pos + n > size) { failed = true; std::memset(out, 0, n); return false; }
            std::memcpy(out, data + pos, n);
            pos += n;
            return true;
        }
        uint8_t u8() { uint8_t v = 0; take(&v, 1); return v; }
        int8_t i8() { int8_t v = 0; take(&v, 1); return v; }
        uint16_t u16() { uint16_t v = 0; take(&v, 2); return v; }
        int16_t i16() { int16_t v = 0; take(&v, 2); return v; }
        uint32_t u32() { uint32_t v = 0; take(&v, 4); return v; }
        int32_t i32() { int32_t v = 0; take(&v, 4); return v; }
        uint64_t u64() { uint64_t v = 0; take(&v, 8); return v; }
        float f32() { float v = 0; take(&v, 4); return v; }
        double f64() { double v = 0; take(&v, 8); return v; }
        std::string str() {
            const uint32_t n = u32();
            if (failed || n > size - pos) { failed = true; return {}; }
            std::string s(reinterpret_cast<const char*>(data + pos), n);
            pos += n;
            return s;
        }
        // Guard for vector lengths: a corrupt count must not allocate the moon.
        uint32_t count() {
            const uint32_t n = u32();
            if (!failed && n > size - pos) failed = true;
            return failed ? 0u : n;
        }
    };

    // Common.cpp
    void write_world(writer& w, const world_record& world);
    bool read_world(reader& r, world_record& world, std::string& error);
    std::string describe_world(const world_record& world);   // what DescribeSnapshot prints
    std::string diff_world(const world_record& a, const world_record& b, bool ignore_ov = false, int max_differences = 1,
                           bool ignore_order = false);

    // ------------------------------------------------------------------
    // The live world, indexed.  Built by both halves from the manager's
    // physics-object table: objects sorted by name, their cores, and the
    // surfaces edges are named against.
    // ------------------------------------------------------------------
    struct live_object {
        IVP_Real_Object* object = nullptr;
        IVP_Core* core = nullptr;
        CK3dEntity* entity = nullptr;
        std::string name;
        uint32_t entity_id = 0;               // the entity's CK_ID (0 for an object IVP owns): tells two same-named bodies apart
        const char* surface_base = nullptr;   // the compact surface's bytes (polygons), nullptr for a ball
        uint32_t surface_size = 0;
        const IVP_Compact_Edge* ball_edge = nullptr;   // the balls' shared dummy edge (balls only)
    };

    // Open addressing avoids per-node allocations. No traversal order leaks into a record.
    class ptr_index {
    public:
        void reserve(size_t n) {
            size_t want = 16;
            while (want < 2 * n + 2) want <<= 1;
            if (want > slots_.size()) rehash(want);
        }
        // false (and nothing changed) when `key` is present already.
        bool emplace(const void* key, int32_t value) {
            if (!key) return false;
            if (2 * (size_ + 1) > slots_.size()) rehash(slots_.empty() ? 16 : 2 * slots_.size());
            const size_t mask = slots_.size() - 1;
            for (size_t i = hash(key) & mask;; i = (i + 1) & mask) {
                if (!slots_[i].first) {
                    slots_[i] = {key, value};
                    ++size_;
                    return true;
                }
                if (slots_[i].first == key) return false;
            }
        }
        int32_t find(const void* key) const {
            if (!key || slots_.empty()) return -1;
            const size_t mask = slots_.size() - 1;
            for (size_t i = hash(key) & mask;; i = (i + 1) & mask) {
                if (!slots_[i].first) return -1;
                if (slots_[i].first == key) return slots_[i].second;
            }
        }
        size_t size() const { return size_; }

    private:
        static size_t hash(const void* key) {
            uint64_t x = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(key));
            x ^= x >> 29;
            x *= 0xbf58476d1ce4e5b9ull;
            x ^= x >> 32;
            return static_cast<size_t>(x);
        }
        void rehash(size_t n) {
            std::vector<std::pair<const void*, int32_t>> old;
            old.swap(slots_);
            slots_.assign(n, {nullptr, -1});
            size_ = 0;
            for (const auto& e: old)
                if (e.first) emplace(e.first, e.second);
        }
        std::vector<std::pair<const void*, int32_t>> slots_;
        size_t size_ = 0;
    };

    struct live_world {
        CKIpionManager* physics = nullptr;
        IVP_Environment* env = nullptr;
        std::vector<live_object> objects;                 // sorted by name, then by entity id
        ptr_index by_object;
        std::multimap<std::string, int32_t> by_name;      // empty when indexed without names (the capture)
        int32_t index_of(const IVP_Real_Object* o) const { return by_object.find(o); }
        // Match transferred names by occurrence and local names by entity ID.
        int32_t find_by_occurrence(const std::string& name, size_t occurrence) const {
            auto range = by_name.equal_range(name);
            for (auto it = range.first; it != range.second; ++it, --occurrence)
                if (occurrence == 0) return it->second;
            return -1;
        }
        int32_t find_by_name(const std::string& name, uint32_t entity_id) const {
            auto range = by_name.equal_range(name);
            if (range.first == range.second) return -1;
            if (std::next(range.first) == range.second) return range.first->second;
            for (auto it = range.first; it != range.second; ++it)
                if (objects[static_cast<size_t>(it->second)].entity_id == entity_id) return it->second;
            return -1;
        }
        // The object a core belongs to (its first object), or -1.
        int32_t index_of_core(const IVP_Core* core) const {
            if (!core || core->objects.len() == 0) return -1;
            return index_of(core->objects.element_at(0));
        }
    };

    // Index every physicalized object.  Fails on a missing environment and on
    // an object with a phantom controller (the savestate fails closed on
    // phantoms).  Same-named bodies are allowed and ordered by entity id.
    bool index_live_world(CKIpionManager* physics, live_world& out, std::string& error, bool names = true);

    // Name an edge, or resolve one.  resolve returns nullptr when the offset
    // is outside the object's surface or the object has the wrong type.
    edge_ref name_edge(const live_world& live, const IVP_Real_Object* object, const IVP_Compact_Edge* edge,
                       IVP_SYNAPSE_POLYGON_STATUS status);
    const IVP_Compact_Edge* resolve_edge(const live_world& live, const edge_ref& ref);

    // A readable name for messages.
    std::string describe_edge(const world_record& world, const edge_ref& ref);

    using controller_alias = ControllerAlias;
    // A controller's name as the blob records it: its own, or the alias.
    inline std::string recorded_controller_name(const controller_alias* alias, const char* name) {
        std::string out = name ? name : "";
        if (alias && *alias && name) {
            std::string aliased;
            if ((*alias)(name, aliased)) out = std::move(aliased);
        }
        return out;
    }

    // Capture.cpp
    bool capture_world(CKIpionManager* physics, world_record& out, std::string& error, SnapshotReport* report);

    // Restore.cpp
    // `checked`: the record was found right against itself before.
    bool restore_world(CKIpionManager* physics, const world_record& world, uint32_t flags, std::string& error,
                       SnapshotReport* report, const SnapshotRemap* remap, bool checked);

    // Append a capped warning.
    void warn(SnapshotReport* report, const std::string& line);
}
