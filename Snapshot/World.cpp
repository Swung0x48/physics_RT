#include "World.h"

#if PHYSICS_WORLD_SNAPSHOTS
#include "Internal.h"
#include "ivp_surman_polygon.hxx"
#include "ivp_compact_surface.hxx"
#include <algorithm>
#include <cstring>

namespace {
using namespace physics_rt;

const IVP_Compact_Surface* compact(CKIpionManager& m, IVP_SurfaceManager* surface) {
    for (int i = 0; i < m.m_CollisionSurfaceOwners.len(); ++i) {
        auto* item = m.m_CollisionSurfaceOwners.element_at(i);
        if (item && item->m_SurfaceManager == surface) return item->m_CompactSurface;
    }
    return nullptr;
}

bool matches(const Surface& stored, const IVP_Compact_Surface* shape) {
    if (!shape) return stored.bytes.empty();
    return stored.bytes.size() == size_t(shape->get_size()) &&
           !std::memcmp(stored.bytes.data(), shape, stored.bytes.size());
}

struct Muted {
    CKIpionManager& manager;
    Muted(CKIpionManager& m, const std::vector<CK_ID>& handles) : manager(m) {
        manager.m_RestoringSnapshot = true;
        manager.m_HandleBehaviors = &handles;
    }
    ~Muted() {
        manager.m_RestoringSnapshot = false;
        manager.m_HandleBehaviors = nullptr;
    }
};

class BytesReader final : public CKSnapshotReader {
public:
    explicit BytesReader(const std::vector<uint8_t>& bytes) : at_(bytes.data()), left_(bytes.size()) {}
    CKDWORD Remaining() const override { return CKDWORD(left_); }
    CKBOOL Read(void* data, CKDWORD n) override {
        if (n > left_) return FALSE;
        if (n) std::memcpy(data, at_, n);
        at_ += n;
        left_ -= n;
        return TRUE;
    }
    const uint8_t* Skip(size_t n) {
        const uint8_t* from = n <= left_ ? at_ : nullptr;
        if (from) at_ += n, left_ -= n;
        return from;
    }

private:
    const uint8_t* at_;
    size_t left_;
};

} // namespace

// The bytes of a section and what they say, whatever the world is like.
struct physics_rt::Section {
    std::vector<uint8_t> bytes;
    bool present = false;
    const uint8_t* solver = nullptr;   // in `bytes`
    uint32_t solver_bytes = 0;
    uint64_t environment = 0, serial = 0;
    double gravity[3] = {};
    float factor = 0;
    std::map<CK_ID, Recipe> bodies;
    std::vector<std::string> names;    // of the bodies, in their order
    std::vector<uint32_t> versions;
    std::shared_ptr<const Controllers> controllers;
    savestate::world_record world;     // the solver's bytes, from the first Load on
    bool decoded = false, checked = false;
};

PhysicsWorldState::PhysicsWorldState(CKIpionManager& manager) : manager_(manager) {}
PhysicsWorldState::~PhysicsWorldState() = default;

bool physics_rt::Recipe::same_body(const Recipe& o) const {
    return life == o.life && radius == o.radius && mass == o.mass && linear == o.linear && angular == o.angular &&
           fixed == o.fixed && frozen == o.frozen && collision == o.collision && automatic == o.automatic &&
           center == o.center && centers.size() == o.centers.size() && radii == o.radii && surface == o.surface &&
           std::equal(centers.begin(), centers.end(), o.centers.begin());
}

bool physics_rt::Recipe::transfer(Stream stream) {
    return stream.fields(life, matrix, radius, mass, linear, angular, friction, elasticity,
                         fixed, frozen, collision, automatic, center) &&
           stream.array(centers) && stream.array(radii) &&
           stream.text(surface) && stream.text(group);
}

void PhysicsWorldState::Clear() {
    ++environment_;
    generation_ = 0;
    live_.clear();
    surfaces_.clear();
    pool_.clear();
    compared_ = false;
    section_.reset();
}

void PhysicsWorldState::Created(const CKIpionManager::PhysicsCreateParams& p) {
    if (manager_.m_RestoringSnapshot) return;
    auto& r = live_[p.target->GetID()];
    r.life = ++generation_;
    r.matrix = p.target->GetWorldMatrix();
    r.radius = p.ballRadius;
    r.mass = p.mass;
    r.linear = p.linearSpeedDampening;
    r.angular = p.rotSpeedDampening;
    r.fixed = p.fixed;
    r.frozen = p.startFrozen;
    r.collision = p.enableCollision;
    r.automatic = p.autoCalcMassCenter;
    r.center = p.shiftMassCenter ? *p.shiftMassCenter : VxVector(0, 0, 0);
    r.surface = p.collisionSurface ? p.collisionSurface : "";
    // The creation arrays are borrowed. Multi-ball offsets and radii are
    // lost after construction. Named polygon geometry is still available
    // from the surface cache and is read only when taking a snapshot.
    r.centers.resize(p.ballCount);
    r.radii.resize(p.ballCount);
    for (int i = 0; i < p.ballCount; ++i) {
        r.centers[i] = p.ballPositions ? p.ballPositions[i] : VxVector(0, 0, 0);
        r.radii[i] = p.ballRadii ? p.ballRadii[i] : p.ballRadius;
    }
}

bool PhysicsWorldState::create(CK_ID id, Recipe& r) {
    auto& ck = *manager_.m_Context;
    auto* entity = static_cast<CK3dEntity*>(ck.GetObject(id));
    entity->SetWorldMatrix(r.matrix, TRUE);
    if (r.centers.empty() && !r.surface.empty() && !manager_.GetCollisionSurface(r.surface.c_str()))
        return false;
    auto* material = new IVP_Material_Simple(r.friction, r.elasticity);
    int rc = manager_.CreatePhysicsObjectOnParameters(
        entity, 0, nullptr, int(r.centers.size()), r.centers.data(), r.radii.data(),
        0, nullptr, r.radius, r.surface.data(), r.automatic ? nullptr : &r.center,
        r.fixed, material, r.mass, r.group.empty() ? nullptr : r.group.data(), r.frozen, r.collision, r.automatic,
        r.linear, r.angular);
    if (rc != CK_OK) {
        delete material;
        return false;
    }
    manager_.OwnMaterial(entity, material);
    return true;
}

// A compact surface never changes once it has a name, so its bytes are compared
// only after a surface was added or removed.
void PhysicsWorldState::compare_surfaces() const {
    if (compared_) return;
    for (auto& [name, versions] : surfaces_) {
        versions.live.reset();
        auto* surface = manager_.GetCollisionSurface(name.c_str());
        if (!surface) continue;
        const auto* shape = compact(manager_, surface);
        auto same = std::find_if(versions.all.begin(), versions.all.end(), [&](uint32_t i) { return matches(pool_[i], shape); });
        if (same == versions.all.end()) {
            const auto* data = reinterpret_cast<const uint8_t*>(shape);
            Surface copy{name, {}};
            if (data) copy.bytes.assign(data, data + shape->get_size());
            same = versions.all.insert(same, uint32_t(pool_.size()));
            pool_.push_back(std::move(copy));
        }
        versions.live = *same;
    }
    compared_ = true;
}

std::vector<uint32_t> PhysicsWorldState::live_surfaces() const {
    compare_surfaces();
    std::vector<uint32_t> list;
    for (auto& [name, versions] : surfaces_)
        if (versions.live) list.push_back(*versions.live);
    return list;
}

CKSTRING PhysicsWorldState::Save(CKSnapshotWriter& out) const {
    auto& m = manager_;
    auto* env = m.GetEnvironment();
    Stream io{&out, nullptr};
    bool present = env != nullptr;
    if (!io.field(present)) return "section limit";
    if (!env) return nullptr;
    if (m.m_CallbackProcessingDepth || m.m_ResetRequested) return "physics is busy";
    if (m.m_PostSimulateCallbacks && m.m_PostSimulateCallbacks->m_HasCallbacks)
        return "post-simulation work is pending";
    std::vector<uint8_t> blob;
    SnapshotReport report{};
    if (!m.CaptureSnapshot(blob, error_, &report)) return error_.c_str();
    // IVP owns the static body for anchors. Every other body needs a CK recipe.
    if (!env->get_static_object() || report.objects != uint32_t(m.m_PhysicsObjects.Size()) + 1)
        return "unowned solver body";
    auto* gravity = env->get_gravity();
    double g[3] = {double(gravity->k[0]), double(gravity->k[1]), double(gravity->k[2])};
    auto serial = generation_, environment = environment_;
    auto count = uint32_t(m.m_PhysicsObjects.Size());
    if (!io.array(blob) || !io.fields(environment, g, m.m_PhysicsTimeFactor, serial, count)) return "section limit";
    for (auto& [key, body] : live_) {
        auto it = m.m_PhysicsObjects.Find(key);
        if (it == m.m_PhysicsObjects.End()) continue;
        auto* real = (*it).m_RealObject;
        if (!real || !real->get_name()) return "missing solver body name";
        std::string name = real->get_name();
        auto* entity = m.m_Context->GetObject(key);
        if (!entity || !entity->GetName() || name != entity->GetName()) return "physics entity renamed";
        if (body.centers.empty() && !body.surface.empty() &&
            m.GetCollisionSurface(body.surface.c_str()) != real->get_surface_manager())
            return "missing or replaced collision surface";
        auto record = body;
        // These properties are still available on the live body.
        record.group = real->nocoll_group_ident;
        auto* material = real->l_default_material;
        record.friction = material ? float(material->get_friction_factor()) : 0.0f;
        record.elasticity = material ? float(material->get_elasticity()) : 0.0f;
        auto id = key;
        if (!io.field(id) || !io.text(name) || !record.transfer(io)) return "body record";
        --count;
    }
    if (count) return "body without a creation record";

    auto versions = live_surfaces();
    if (!io.array(versions)) return "surface index";
    return capture_controllers(m, io, blocks_, error_) ? nullptr : error_.c_str();
}

CKSTRING PhysicsWorldState::Check(CKSnapshotReader& in) const {
    return const_cast<PhysicsWorldState*>(this)->read(in, false);
}

CKSTRING PhysicsWorldState::Load(CKSnapshotReader& in) {
    return read(in, true);
}

// Null when section_ is what `in` holds.
CKSTRING PhysicsWorldState::parse(CKSnapshotReader& in) {
    incoming_.resize(in.Remaining());
    if (!in.Read(incoming_.data(), CKDWORD(incoming_.size()))) return "short physics section";
    if (section_ && section_->bytes == incoming_) return nullptr;
    section_.reset();
    auto now = std::make_unique<Section>();
    auto& s = *now;
    s.bytes.swap(incoming_);
    BytesReader bytes(s.bytes);
    Stream io{nullptr, &bytes};
    if (!io.field(s.present)) return "short physics section";
    if (s.present) {
        uint32_t count;
        if (!io.field(s.solver_bytes) || !(s.solver = bytes.Skip(s.solver_bytes)) ||
            !io.fields(s.environment, s.gravity, s.factor, s.serial, count)) return "short physics section";
        for (uint32_t i = 0; i < count; ++i) {
            CK_ID id;
            std::string name;
            if (!io.field(id) || !io.text(name)) return "invalid body recipe";
            auto& body = s.bodies[id];
            if (!body.transfer(io) || body.centers.size() != body.radii.size()) return "invalid body recipe";
            s.names.push_back(std::move(name));
        }
        if (s.names.size() != s.bodies.size()) return "invalid body recipe";
        if (!io.array(s.versions)) return "surface index";
        if (!(s.controllers = read_controllers(io, error_))) return error_.c_str();
    }
    if (bytes.Remaining()) return "physics section is too long";
    section_ = std::move(now);
    return nullptr;
}

CKSTRING PhysicsWorldState::read(CKSnapshotReader& in, bool apply) {
    if (auto* why = parse(in)) return why;
    auto& s = *section_;
    auto& m = manager_;
    auto* env = m.GetEnvironment();
    auto& ck = *m.m_Context;
    if (s.present != (env != nullptr)) return "physics environment changed";
    if (!env) return nullptr;
    if (m.m_CallbackProcessingDepth || m.m_ResetRequested) return "physics is busy";
    if (m.m_PostSimulateCallbacks && m.m_PostSimulateCallbacks->m_HasCallbacks)
        return "post-simulation work is pending";
    if (s.environment != environment_) return "physics environment replaced";
    auto& target = s.bodies;
    const auto kept = [&](CK_ID id, const Recipe& saved) {
        auto now = live_.find(id);
        return now != live_.end() && now->second.same_body(saved);
    };
    std::set<CK_ID> remove;
    std::vector<CK_ID> create_ids;
    auto name = s.names.begin();
    for (auto& [id, recipe] : target) {
        auto* entity = ck.GetObject(id);
        if (!CKIsChildClassOf(entity, CKCID_3DENTITY)) return "missing physics entity";
        auto* current = entity->GetName();
        if (!current || *name++ != current) return "physics entity renamed";
        if (m.m_PhysicsObjects.Find(id) == m.m_PhysicsObjects.End() || !kept(id, recipe)) create_ids.push_back(id);
    }
    for (auto i = m.m_PhysicsObjects.Begin(); i != m.m_PhysicsObjects.End(); ++i) {
        auto saved = target.find(i.GetKey());
        if (saved == target.end() || (!create_ids.empty() && !kept(i.GetKey(), saved->second))) remove.insert(i.GetKey());
    }

    const auto& versions = s.versions;
    std::map<std::string, const Surface*> required;
    std::vector<std::string> drop;
    const bool same = versions == live_surfaces();  // by name, one number per version
    if (!same) for (auto index : versions) {
        if (index >= pool_.size()) return "surface history expired";
        required.emplace(pool_[index].name, &pool_[index]);
    }
    if (!same) for (auto& [name, history] : surfaces_) {
        if (!history.live) continue;
        auto* live = m.GetCollisionSurface(name.c_str());
        auto saved = required.find(name);
        if (saved != required.end() && saved->second == &pool_[*history.live]) {
            required.erase(saved);
            continue;
        }
        for (auto it = m.m_PhysicsObjects.Begin(); it != m.m_PhysicsObjects.End(); ++it)
            if (!remove.count(it.GetKey()) && (*it).m_RealObject->get_surface_manager() == live)
                return "changed surface still in use";
        drop.push_back(name);
    }
    for (auto& [name, surface] : required)
        if (surface->bytes.empty()) return "external surface cannot be recreated";

    // The private solver bytes came from CaptureSnapshot. Check the proposed
    // body directory above, then let RestoreSnapshot decode the solver once
    // after rebuilding the bodies, controllers and gravity it expects.
    if (!apply) return check_controllers(m, *s.controllers, target, error_) ? nullptr : error_.c_str();
    if (!s.decoded) {
        savestate::reader solver(s.solver, s.solver_bytes);
        if (!savestate::read_world(solver, s.world, error_)) return error_.c_str();
        s.decoded = true;
    }

    if (const auto version = in.GetBehaviorVersion(); !version || handles_version_ != version) {
        handles_.clear();
        const int count = ck.GetObjectsCountByClassID(CKCID_BEHAVIOR);
        const CK_ID* ids = ck.GetObjectsListByClassID(CKCID_BEHAVIOR);
        for (int i = 0; i < count; ++i)
            if (auto* b = static_cast<CKBehavior*>(ck.GetObject(ids[i]));
                b && CKIpionManager::IsPhysicsHandleBehavior(b->GetPrototypeGuid())) handles_.push_back(ids[i]);
        handles_version_ = version;
    }
    Muted mute(m, handles_);
    auto rebuild = [&] {
        for (CK_ID key : remove) {
            auto it = m.m_PhysicsObjects.Find(key);
            if (it != m.m_PhysicsObjects.End()) (*it).m_RealObject->delete_silently();
        }
        for (const auto& name : drop)
            if (!m.RemoveCollisionSurface(name.c_str())) return false;
        for (auto& [name, surface] : required) {
            auto* data = static_cast<IVP_Compact_Surface*>(ivp_malloc_aligned(surface->bytes.size(), 16));
            if (!data) return false;
            std::memcpy(data, surface->bytes.data(), surface->bytes.size());
            m.AddCollisionSurface(name.c_str(), new IVP_SurfaceManager_Polygon(data), data);
        }
        std::sort(create_ids.begin(), create_ids.end(), [&](CK_ID a, CK_ID b) {
            const int order = std::strcmp(ck.GetObject(a)->GetName(), ck.GetObject(b)->GetName());
            return order ? order < 0 : a < b;
        });
        for (CK_ID key : create_ids)
            if (auto recipe = target.at(key); !create(key, recipe)) return false;
        return true;
    };
    if (!load_controllers(m, *s.controllers, remove, rebuild, error_)) return error_.c_str();
    m.m_PhysicsTimeFactor = s.factor;
    m.m_PhysicsDeltaTime = m.m_DeltaTime * s.factor;
    auto* gravity = env->get_gravity();
    const auto& g = s.gravity;
    if (g[0] != gravity->k[0] || g[1] != gravity->k[1] || g[2] != gravity->k[2]) {
        IVP_U_Point point(g[0], g[1], g[2]);
        env->set_gravity(&point);
    }
    if (!savestate::restore_world(&m, s.world, SnapshotStrict, error_, nullptr, nullptr, s.checked))
        return error_.c_str();
    s.checked = true;
    // Only making a body or taking one away runs code that asks or moves its entity. Forces, springs, joints,
    // listeners and contacts write the parameter that holds them, and no output.
    if (remove.empty() && create_ids.empty()) in.OwnStateOnly();
    if (live_.size() != target.size() || !remove.empty() || !create_ids.empty()) {
        live_ = target;
    } else {
        // The same bodies: only the places they were made at can differ, and what Save asks the body for.
        auto saved = target.begin();
        for (auto& [id, body] : live_) body.matrix = (saved++)->second.matrix;
    }
    generation_ = s.serial;
    return nullptr;
}
#endif
