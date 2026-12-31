#include "World.h"

#if PHYSICS_WORLD_SNAPSHOTS
#include "../PhysicsCallback.h"
#include "BehaviorState.h"
#include <cstring>

namespace physics_rt {
namespace {

Kind kind(CKBehavior* b) {
    if (!b || !b->IsUsingFunction()) return Kind::other;
    auto id = b->GetPrototypeGuid();
    if (id == CKGUID(0x7435488d, 0x201d1188)) return Kind::listener;
    if (id == CKGUID(0x199e4cf1, 0x545a78fe)) return Kind::contact;
    if (id == CKGUID(0x56e20c57, 0xb926068)) return Kind::force;
    if (id == CKGUID(0x24a06a3a, 0x07100fce)) return Kind::spring;
    if (id == CKGUID(0x5e624f0a, 0x35160450) || id == CKGUID(0x41cd3653, 0x0de60c1d) ||
        id == CKGUID(0x2973360e, 0x23d31aa7)) return Kind::joint;
    return Kind::other;
}

template<class T> struct Entry { CK_ID id; T data; };
struct Force { CK_ID id, body; int exists; int reserved; double position[3], force[3]; };
struct Callback { CK_ID id; int slot; };

CKBehavior* block(CKIpionManager& m, CK_ID id) {
    return CKBehavior::Cast(m.m_Context->GetObject(id));
}

bool changed(CKBehavior* b, const std::set<CK_ID>& removed, bool pair) {
    if (removed.empty()) return false;
    auto* first = b->GetTarget();
    auto* second = pair ? b->GetInputParameterObject(0) : nullptr;
    return (first && removed.count(first->GetID())) || (second && removed.count(second->GetID()));
}

} // namespace

struct Controllers {
    std::vector<Entry<PhysicsCollisionListenerState>> listeners;
    std::vector<Entry<PhysicsContactState>> contacts;
    std::vector<Entry<PhysicsSpringState>> springs;
    std::vector<Entry<JointImage>> joints;
    std::vector<Force> forces;
    std::vector<PhysicsContactRecordState> records;
    std::vector<Callback> queue;

    bool transfer(Stream io, std::string& error) {
        if (io.array(listeners) && io.array(contacts) && io.array(springs) && io.array(joints) &&
            io.array(forces) && io.array(records) && io.array(queue)) return true;
        error = "invalid controller section";
        return false;
    }
};

bool owns_controller(CKParameter* p) {
    auto* b = CKBehavior::Cast(p->GetOwner());
    auto k = kind(b);
    return k != Kind::other && b->GetLocalParameter(k == Kind::contact ? 1 : 0) == p;
}

bool capture_controllers(CKIpionManager& m, Stream io, ControllerBlocks& blocks, std::string& error) {
    Controllers state;
    auto& ck = *m.m_Context;
    if (const auto version = io.writer->GetBehaviorVersion(); blocks.version != version) {
        blocks.list.clear();
        int count = ck.GetObjectsCountByClassID(CKCID_BEHAVIOR);
        auto* ids = ck.GetObjectsListByClassID(CKCID_BEHAVIOR);
        for (int i = 0; i < count; ++i)
            if (const auto k = kind(block(m, ids[i])); k != Kind::other) blocks.list.emplace_back(ids[i], k);
        blocks.version = version;
    }
    for (const auto& [key, k] : blocks.list) {
        auto* b = block(m, key);
        switch (k) {
        case Kind::listener:
            state.listeners.push_back({key, {}});
            GetPhysicsCollisionListener(b, &state.listeners.back().data);
            break;
        case Kind::contact:
            state.contacts.push_back({key, {}});
            GetPhysicsContact(b, &state.contacts.back().data);
            if (state.contacts.back().data.groupOutputCount > PHYSICS_CONTACT_GROUPS) {
                error = "too many contact groups";
                return false;
            }
            break;
        case Kind::spring:
            state.springs.push_back({key, {}});
            GetPhysicsSpring(b, &state.springs.back().data);
            if (state.springs.back().data.exists < 0) {
                error = "detached spring " + std::to_string(key);
                return false;
            }
            break;
        case Kind::force: {
            Force f{};
            f.id = key;
            if (!PhysicsForceBody(m, b, f.body) || !GetPhysicsForce(b, &f.exists, f.position, f.force)) {
                error = "missing force " + std::to_string(key);
                return false;
            }
            state.forces.push_back(f);
            break;
        }
        case Kind::joint:
            state.joints.push_back({key, {}});
            if (!joint_block_get(&m, key, state.joints.back().data, error)) return false;
            break;
        default: break;
        }
    }
    const int n = GetPhysicsContactRecords(&ck, nullptr, 0);
    if (n < 0) { error = "contact records unavailable"; return false; }
    state.records.resize(n);
    if (n) GetPhysicsContactRecords(&ck, state.records.data(), n);
    auto* q = m.m_PreSimulateCallbacks;
    for (int slot = 0; q && slot < 3; ++slot) {
        auto& list = q->m_Callbacks[slot];
        for (int i = 0; i < list.len(); ++i) {
            auto* cb = list.element_at(i);
            if (!cb || cb->IsTransient() || !cb->GetBehavior()) {
                error = "external PreSimulate callback";
                return false;
            }
            state.queue.push_back({cb->m_BehaviorID, slot});
        }
    }
    return state.transfer(io, error);
}

std::shared_ptr<const Controllers> read_controllers(Stream io, std::string& error) {
    auto state = std::make_shared<Controllers>();
    return state->transfer(io, error) ? state : nullptr;
}

bool check_controllers(CKIpionManager& m, const Controllers& state, const std::map<CK_ID, Recipe>& bodies,
                       std::string& error) {
    error = "controller owner or body is missing";
    for (auto& l : state.listeners)
        if (!block(m, l.id) || (l.data.exists && !bodies.count(l.data.body))) return false;
    for (auto& c : state.contacts)
        if (!block(m, c.id) || (c.data.exists && !bodies.count(c.data.target))) return false;
    for (auto& s : state.springs)
        if (!block(m, s.id) || (s.data.exists && (!bodies.count(s.data.body[0]) ||
                                                   !bodies.count(s.data.body[1])))) return false;
    for (auto& j : state.joints)
        if (!block(m, j.id) || j.data.size > sizeof(j.data.bytes)) return false;
    for (auto& f : state.forces)
        if (!block(m, f.id) || (f.body && !bodies.count(f.body))) return false;
    for (auto& cb : state.queue)
        if (!m.m_PreSimulateCallbacks || !block(m, cb.id) || cb.slot < 0 || cb.slot > 2) return false;
    error.clear();
    return true;
}

bool load_controllers(CKIpionManager& m, const Controllers& state, const std::set<CK_ID>& removed,
                      const std::function<bool()>& bodies, std::string& error) {
    error = "could not detach physics controllers";
    auto* q = m.m_PreSimulateCallbacks;
    if (q) q->Clear();
    for (auto& f : state.forces) {
        auto* b = block(m, f.id);
        if (!SetPhysicsForce(b, 0, f.position, f.force)) return false;
    }
    for (auto& s : state.springs)
        if (changed(block(m, s.id), removed, true)) ReleasePhysicsSpring(block(m, s.id));
    for (auto& j : state.joints) {
        auto* b = block(m, j.id);
        JointImage now{};
        if (!joint_block_get(&m, j.id, now, error)) return false;
        if (now.size && (changed(b, removed, true) || now.size != j.data.size ||
                         std::memcmp(now.bytes, j.data.bytes, now.size)))
            b->CallCallbackFunction(CKM_BEHAVIORRESET);
        if (!now.size) {
            void* none = nullptr;
            b->SetLocalParameterValue(0, &none);
        }
    }
    if (!bodies()) { error = "could not recreate a body or collision surface"; return false; }
    error = "collision listener or continuous contact";
    for (auto& l : state.listeners)
        if (!SetPhysicsCollisionListener(block(m, l.id), &l.data)) return false;
    for (auto& c : state.contacts)
        if (!SetPhysicsContact(block(m, c.id), &c.data)) return false;
    if (!SetPhysicsContactRecords(m.m_Context, state.records.data(), int(state.records.size()))) return false;
    error = "force or spring";
    for (auto& f : state.forces)
        if (f.exists && !PhysicsForceAttach(m, block(m, f.id), f.body, f.position, f.force)) return false;
    for (auto& s : state.springs) {
        auto* b = block(m, s.id);
        PhysicsSpringState now{};
        GetPhysicsSpring(b, &now);
        if (std::memcmp(&now, &s.data, sizeof(now)) && !CreatePhysicsSpring(b, &s.data)) return false;
    }
    std::vector<uint32_t> ids;
    std::vector<int16_t> orders;
    for (auto& j : state.joints) {
        if (!j.data.size) continue;
        JointImage now{};
        if (!joint_block_get(&m, j.id, now, error)) return false;
        if (!now.size && !joint_block_set(&m, j.id, j.data, error)) return false;
        ids.push_back(j.id);
        orders.push_back(j.data.order[0]);
        orders.push_back(j.data.order[1]);
    }
    uint32_t moved = 0;
    if (!ids.empty() && !joint_blocks_order(&m, ids.data(), orders.data(), uint32_t(ids.size()), moved, error))
        return false;
    for (auto& cb : state.queue) {
        void* task = MakePhysicsCallback(&m, block(m, cb.id));
        if (!task || !InsertPhysicsCallback(&m, cb.slot, q->m_Callbacks[cb.slot].len(), task)) {
            error = "cannot rebuild PreSimulate callback " + std::to_string(cb.id);
            return false;
        }
    }
    error.clear();
    return true;
}
} // namespace physics_rt
#endif
