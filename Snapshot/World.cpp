#include "World.h"

#if PHYSICS_WORLD_SNAPSHOTS
#include "BehaviorState.h"
#include "Joint.h"
#include "ivp_compact_surface.hxx"
#include <algorithm>
#include <cstring>

namespace {

// Which local parameter of a block holds its controller, listener or contact data, or -1.
int handle_slot(CKBehavior* b) {
    if (!b || !b->IsUsingFunction()) return -1;
    const auto id = b->GetPrototypeGuid();
    if (id == CKGUID(0x199e4cf1, 0x545a78fe)) return 1;    // PhysicsContinuousContact
    if (id == CKGUID(0x2c015f2b, 0x5b147512)) return -1;   // PhysicsBuoyancy keeps none
    return CKIpionManager::IsPhysicsHandleBehavior(id) ? 0 : -1;
}

// What the manager keeps outside the region and changes while the environment lives. The lists and the table are heads
// of memory in the region, so their bytes do.
template<class F> void each_field(CKIpionManager& m, F f) {
    f(m.m_MovableObjects), f(m.m_MaterialOwners), f(m.m_LiquidSurfaces), f(m.m_PrivateCollisionSurfaceOwners);
    f(m.m_PhysicsObjects);
    f(m.m_DeltaTime), f(m.m_PhysicsDeltaTime), f(m.m_PhysicsTimeFactor), f(m.m_BallPieceSeed);
}

template<class T> void write(CKSnapshotWriter& out, const std::vector<T>& list) {
    const auto n = static_cast<uint32_t>(list.size());
    out.Write(&n, sizeof(n));
    out.Write(list.data(), static_cast<CKDWORD>(n * sizeof(T)));
}
template<class T> bool read(CKSnapshotReader& in, std::vector<T>& list) {
    uint32_t n;
    if (!in.Read(&n, sizeof(n)) || n > in.Remaining() / sizeof(T)) return false;
    list.resize(n);
    return in.Read(list.data(), static_cast<CKDWORD>(n * sizeof(T)));
}

// A section in memory.
struct Kept final : CKSnapshotWriter {
    explicit Kept(CKQWORD version) : version(version) {}
    CKBOOL Write(const void* data, CKDWORD n) override {
        auto* from = static_cast<const uint8_t*>(data);
        bytes.insert(bytes.end(), from, from + n);
        return TRUE;
    }
    CKQWORD GetBehaviorVersion() const override { return version; }
    std::vector<uint8_t> bytes;
    CKQWORD version;
};
struct Present final : CKSnapshotReader {
    explicit Present(const Kept& from) : from(from) {}
    CKDWORD Remaining() const override { return static_cast<CKDWORD>(from.bytes.size() - at); }
    CKBOOL Read(void* data, CKDWORD n) override {
        if (n > Remaining()) return FALSE;
        if (n) std::memcpy(data, from.bytes.data() + at, n);
        at += n;
        return TRUE;
    }
    CKQWORD GetBehaviorVersion() const override { return from.version; }
    const Kept& from;
    size_t at = 0;
};

} // namespace

// What a section says before the bytes of the region. Zeros follow up to a multiple of Align, so that the region stays
// in its place in the section when a body comes or goes: the service shares equal pieces of two snapshots by place.
struct PhysicsWorldState::Record {
    static constexpr size_t Align = 4096;
    uint64_t environment = 0;  // 0: there was none
    std::vector<uint32_t> surfaces;
    std::vector<CK_ID> blocks;
    std::vector<void*> handles;
    std::vector<CK_ID> bodies;
    std::vector<uint32_t> parts;
    CKDWORD padding = 0;
};

void PhysicsWorldState::Clear() {
    ++environment_;
    for (auto& s : surfaces_)
        if (!s.live) {
            delete s.manager;
            if (s.shape) ivp_free_aligned(s.shape);
        }
    surfaces_.erase(std::remove_if(surfaces_.begin(), surfaces_.end(), [](auto& s) { return !s.live; }), surfaces_.end());
    for (auto& s : surfaces_) s.known = false;
}

void PhysicsWorldState::AddedSurface(const char* name, IVP_SurfaceManager*& manager, IVP_Compact_Surface*& shape) {
    for (auto& s : surfaces_) {
        if (s.live || s.name != name) continue;
        if (s.manager != manager) {
            if (!shape || !s.shape || shape->get_size() != s.shape->get_size() ||
                std::memcmp(shape, s.shape, shape->get_size())) continue;
            delete manager;
            ivp_free_aligned(shape);
            manager = s.manager;
            shape = s.shape;
        }
        s.live = true;
        return;
    }
    surfaces_.push_back({++last_surface_, name, manager, shape, true, false});
}

bool PhysicsWorldState::RemovedSurface(IVP_SurfaceManager* manager) {
    auto s = std::find_if(surfaces_.begin(), surfaces_.end(), [&](auto& s) { return s.manager == manager; });
    if (s == surfaces_.end()) return false;
    if (!s->known) {
        surfaces_.erase(s);
        return false;
    }
    s->live = false;
    return true;
}

CKBOOL PhysicsWorldState::Owns(CKParameter* p) const {
    auto* b = CKBehavior::Cast(p->GetOwner());
    const int slot = handle_slot(b);
    return slot >= 0 && b->GetLocalParameter(slot) == p;
}

void PhysicsWorldState::find_handles(CKQWORD version) const {
    if (version && handles_version_ == version) return;
    handles_.clear();
    auto& ck = *manager_.m_Context;
    const int count = ck.GetObjectsCountByClassID(CKCID_BEHAVIOR);
    const CK_ID* ids = ck.GetObjectsListByClassID(CKCID_BEHAVIOR);
    for (int i = 0; i < count; ++i) {
        auto* b = CKBehavior::Cast(ck.GetObject(ids[i]));
        if (const int slot = handle_slot(b); slot >= 0) handles_.push_back({ids[i], b->GetLocalParameter(slot)});
    }
    handles_version_ = version;
}

// What the region does not have: work in flight, and what a host keeps beside it.
CKSTRING PhysicsWorldState::busy() const {
    auto& m = manager_;
    if (m.m_CallbackProcessingDepth || m.m_ResetRequested) return "physics is busy";
    if (m.m_PostSimulateCallbacks && m.m_PostSimulateCallbacks->m_HasCallbacks) return "post-simulation work is pending";
    if (m.m_SnapshotGroups) return "the host keeps collision groups";
    if (m.m_PreSimulateCallbacks && m.m_PreSimulateCallbacks->m_HasCallbacks)
        for (auto& list : m.m_PreSimulateCallbacks->m_Callbacks)
            for (int i = 0; i < list.len(); ++i)
                if (auto* c = list.element_at(i); c->IsTransient() || !c->GetBehavior()) return "external PreSimulate callback";
    return nullptr;
}

CKSTRING PhysicsWorldState::Save(CKSnapshotWriter& out) const {
    auto& m = manager_;
    Record now;
    if (m.GetEnvironment()) {
        if (auto* why = busy()) return why;
        now.environment = environment_;
    }
    if (!now.environment) return out.Write(&now.environment, sizeof(now.environment)) ? nullptr : "section limit";
    for (auto& s : surfaces_)
        if (s.live) {
            s.known = true;
            now.surfaces.push_back(s.id);
        }
    find_handles(out.GetBehaviorVersion());
    for (auto& handle : handles_) {
        void* value = nullptr;
        handle.slot->GetValue(&value);
        now.blocks.push_back(handle.block);
        now.handles.push_back(value);
    }
    for (auto it = m.m_PhysicsObjects.Begin(); it != m.m_PhysicsObjects.End(); ++it) {
        if ((*it).m_RealObject->get_controller_phantom()) return "phantoms are not supported";
        now.bodies.push_back(it.GetKey());
    }
    const IVP_Region& region = m.m_Region;
    for (int i = 0; i < region.parts(); ++i) now.parts.push_back(static_cast<uint32_t>(region.part_size(i)));
    Kept head(0);
    head.Write(&now.environment, sizeof(now.environment));
    write(head, now.surfaces), write(head, now.blocks), write(head, now.handles), write(head, now.bodies), write(head, now.parts);
    each_field(m, [&](auto& field) { head.Write(&field, sizeof(field)); });
    head.bytes.resize((head.bytes.size() + Record::Align - 1) / Record::Align * Record::Align);
    bool ok = out.Write(head.bytes.data(), static_cast<CKDWORD>(head.bytes.size()));
    for (int i = 0; i < region.parts(); ++i) ok = ok && out.Write(region.part(i), now.parts[i]);
    return ok ? nullptr : "section limit";
}

// Everything that can be wrong is found here, before the first write.
CKSTRING PhysicsWorldState::check(CKSnapshotReader& in, Record& record) const {
    auto& m = manager_;
    if (!in.Read(&record.environment, sizeof(record.environment))) return "short physics section";
    if (record.environment != (m.GetEnvironment() ? environment_ : 0)) return "physics environment replaced";
    if (!record.environment) return nullptr;
    if (auto* why = busy()) return why;
    if (!read(in, record.surfaces) || !read(in, record.blocks) || !read(in, record.handles) || !read(in, record.bodies) ||
        !read(in, record.parts)) return "short physics section";
    for (auto id : record.surfaces)
        if (std::none_of(surfaces_.begin(), surfaces_.end(), [&](auto& s) { return s.id == id; }))
            return "a collision surface is gone";
    find_handles(in.GetBehaviorVersion());
    if (!std::equal(handles_.begin(), handles_.end(), record.blocks.begin(), record.blocks.end(),
                    [](auto& handle, CK_ID block) { return handle.block == block; })) return "the physics blocks changed";
    for (CK_ID id : record.bodies)
        if (!CKIsChildClassOf(m.m_Context->GetObject(id), CKCID_3DENTITY)) return "missing physics entity";
    size_t fields = 0, memory = 0;
    each_field(m, [&](auto& field) { fields += sizeof(field); });
    for (auto size : record.parts) memory += size;
    if (!m.m_Region.fits(record.parts.data(), static_cast<int>(record.parts.size())) || in.Remaining() < fields + memory)
        return "physics section does not fit";
    record.padding = static_cast<CKDWORD>(in.Remaining() - fields - memory);
    return nullptr;
}

// Nothing of the present state is taken down first: what was made since only ends up as free memory.
void PhysicsWorldState::put(CKSnapshotReader& in, const Record& record) {
    auto& m = manager_;
    each_field(m, [&](auto& field) { in.Read(static_cast<void*>(&field), sizeof(field)); });
    in.Skip(record.padding);
    for (size_t i = 0; i < record.parts.size(); ++i) in.Read(m.m_Region.part(static_cast<int>(i)), record.parts[i]);
    for (size_t i = 0; i < handles_.size(); ++i) {
        void* value = nullptr;
        handles_[i].slot->GetValue(&value);
        if (value != record.handles[i]) handles_[i].slot->SetValue(&record.handles[i]);
    }
    // An entity is not made again, but its address is CK's.
    for (CK_ID id : record.bodies) {
        auto* entity = m.m_Context->GetObject(id);
        (*m.m_PhysicsObjects.Find(id)).m_RealObject->client_data = entity;
    }
    const auto wanted = [&](const Surface& s) {
        return std::find(record.surfaces.begin(), record.surfaces.end(), s.id) != record.surfaces.end();
    };
    std::vector<std::string> gone;
    for (auto& s : surfaces_)
        if (s.live && !wanted(s)) gone.push_back(s.name);
    for (auto& name : gone) m.RemoveCollisionSurface(name.c_str());
    for (auto& s : surfaces_)
        if (!s.live && wanted(s)) m.AddCollisionSurface(s.name.c_str(), s.manager, s.shape);
}

CKSTRING PhysicsWorldState::Check(CKSnapshotReader& in) const {
    Record record;
    if (auto* why = check(in, record)) return why;
    in.Skip(in.Remaining());
    return nullptr;
}

CKSTRING PhysicsWorldState::Load(CKSnapshotReader& in) {
    Record record;
    if (auto* why = check(in, record)) return why;
    if (record.environment) put(in, record);
    in.OwnStateOnly();
    return nullptr;
}

// The present state without an address in it: the solver's portable record and what the blocks hold.
bool PhysicsWorldState::describe(std::vector<uint8_t>& out) const {
    auto& m = manager_;
    std::string error;
    if (!m.CaptureSnapshot(out, error)) return false;
    const auto add = [&](const auto& value) {
        auto* bytes = reinterpret_cast<const uint8_t*>(&value);
        out.insert(out.end(), bytes, bytes + sizeof(value));
    };
    for (auto& handle : handles_) {
        auto* b = CKBehavior::Cast(m.m_Context->GetObject(handle.block));
        switch (b->GetPrototypeGuid().d1) {
        case 0x7435488d: {
            PhysicsCollisionListenerState state;
            GetPhysicsCollisionListener(b, &state);
            add(state);
            break;
        }
        case 0x199e4cf1: {
            PhysicsContactState state;
            GetPhysicsContact(b, &state);
            add(state);
            break;
        }
        case 0x24a06a3a: {
            PhysicsSpringState state;
            GetPhysicsSpring(b, &state);
            add(state);
            break;
        }
        case 0x56e20c57: {
            CK_ID body = 0;
            int exists = 0;
            double position[3], force[3];
            if (!PhysicsForceBody(m, b, body) || !GetPhysicsForce(b, &exists, position, force)) return false;
            add(body), add(exists), add(position), add(force);
            break;
        }
        default: {
            physics_rt::JointImage joint{};
            if (!physics_rt::joint_block_get(&m, handle.block, joint, error)) return false;
            add(joint);
        }
        }
    }
    std::vector<PhysicsContactRecordState> records(m.m_ContactManager->GetRecordCount());
    GetPhysicsContactRecords(m.m_Context, records.data(), static_cast<int>(records.size()));
    for (auto& record : records) add(record);
    for (auto& list : m.m_PreSimulateCallbacks->m_Callbacks) {
        add(list.len());
        for (int i = 0; i < list.len(); ++i) add(list.element_at(i)->m_BehaviorID);
    }
    for (auto& s : surfaces_)
        if (s.live) add(s.id);
    return true;
}

// Two runs of the same frames allocate in another order, so their bytes differ. Each is put into the region in turn and
// described there, and then the present is put back, also if that runs out of memory on the way.
CKBOOL PhysicsWorldState::SameState(CKSnapshotReader& a, CKSnapshotReader& b) {
    Record x, y, z;
    if (check(a, x) || check(b, y)) return FALSE;
    if (!x.environment) return TRUE;
    Kept now(a.GetBehaviorVersion());
    if (Save(now)) return FALSE;
    Present back(now);
    if (check(back, z)) return FALSE;
    std::vector<uint8_t> first, second;
    bool same;
    try {
        put(a, x);
        same = describe(first);
        put(b, y);
        same = describe(second) && same && first == second;
    } catch (...) {
        put(back, z);
        throw;
    }
    put(back, z);
    return same;
}
#endif
