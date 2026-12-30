#define PHYSICS_RT_STATE_BUILD
#include "PhysicsSnapshotSlots.h"
#include "CKIpionManager.h"

#include <cstdio>
#include <cstring>
#include <new>
#include <climits>

static int Fail(char *reason, int capacity, const char *message)
{
    if (reason && capacity > 0)
        std::snprintf(reason, capacity, "%s", message);
    return 0;
}

bool CKIpionManager::SnapshotReady(char *reason, int capacity) const
{
    if (!m_Environment)
        return Fail(reason, capacity, "No physics world is active.");
    if (m_CallbackProcessingDepth || m_ResetRequested)
        return Fail(reason, capacity, "The physics world is busy.");
    if (reason && capacity > 0)
        reason[0] = 0;
    return true;
}

int CKIpionManager::SaveSnapshot(int slot, char *reason, int capacity)
{
    if (!SnapshotReady(reason, capacity))
        return 0;
    try
    {
        std::vector<unsigned char> data;
        std::string error;
        if (!CaptureSnapshot(data, error))
            return Fail(reason, capacity, error.c_str());
        if (data.size() > INT_MAX)
            return Fail(reason, capacity, "Physics snapshot is too large.");
        int bytes = (int)data.size();
        m_Snapshots[slot].swap(data);
        return bytes;
    }
    catch (const std::bad_alloc &)
    {
        return Fail(reason, capacity, "Not enough memory to save physics.");
    }
}

int CKIpionManager::CheckSnapshot(int slot, char *reason, int capacity) const
{
    if (!SnapshotReady(reason, capacity))
        return 0;
    auto it = m_Snapshots.find(slot);
    if (it == m_Snapshots.end())
        return Fail(reason, capacity, "Unknown physics snapshot slot.");
    const auto &data = it->second;
    std::string error;
    return CheckSnapshot(data.data(), data.size(), error) ? 1 : Fail(reason, capacity, error.c_str());
}

int CKIpionManager::LoadSnapshot(int slot, char *reason, int capacity)
{
    if (!SnapshotReady(reason, capacity))
        return 0;
    auto it = m_Snapshots.find(slot);
    if (it == m_Snapshots.end())
        return Fail(reason, capacity, "Unknown physics snapshot slot.");
    const auto &data = it->second;
    std::string error;
    return RestoreSnapshot(data.data(), data.size(), physics_rt::SnapshotStrict, error)
               ? 1 : Fail(reason, capacity, error.c_str());
}

void CKIpionManager::FreeSnapshot(int slot)
{
    m_Snapshots.erase(slot);
}

int CKIpionManager::TakeSnapshot(int slot, unsigned char *data, int bytes, char *reason, int capacity) const
{
    if (!SnapshotReady(reason, capacity))
        return 0;
    auto it = m_Snapshots.find(slot);
    if (it == m_Snapshots.end())
        return Fail(reason, capacity, "Unknown physics snapshot slot.");
    int size = (int)it->second.size();
    if (data)
    {
        if (bytes < size)
            return Fail(reason, capacity, "The physics snapshot buffer is too small.");
        std::memcpy(data, it->second.data(), size);
    }
    return size;
}

int CKIpionManager::PutSnapshot(int slot, const unsigned char *data, int bytes, char *reason, int capacity)
{
    if (!SnapshotReady(reason, capacity))
        return 0;
    if (!data || bytes <= 0)
        return Fail(reason, capacity, "Empty physics snapshot.");
    try
    {
        std::vector<unsigned char> copy(data, data + bytes);
        m_Snapshots[slot].swap(copy);
        return 1;
    }
    catch (const std::bad_alloc &)
    {
        return Fail(reason, capacity, "Not enough memory to store physics.");
    }
}

extern "C" PHYSICS_RT_STATE_API const PhysicsRTSnapshotApi *PHYSICS_RT_CALL PhysicsRT_GetSnapshotApi(unsigned int version)
{
    static const PhysicsRTSnapshotApi api = {
        sizeof(PhysicsRTSnapshotApi), 1,
        [](void *m, int slot, char *reason, int cap) { return static_cast<CKIpionManager *>(m)->SaveSnapshot(slot, reason, cap); },
        [](void *m, int slot, char *reason, int cap) { return static_cast<CKIpionManager *>(m)->CheckSnapshot(slot, reason, cap); },
        [](void *m, int slot, char *reason, int cap) { return static_cast<CKIpionManager *>(m)->LoadSnapshot(slot, reason, cap); },
        [](void *m, int slot) { static_cast<CKIpionManager *>(m)->FreeSnapshot(slot); },
        [](void *m, int slot, unsigned char *data, int bytes, char *reason, int cap) {
            return static_cast<CKIpionManager *>(m)->TakeSnapshot(slot, data, bytes, reason, cap);
        },
        [](void *m, int slot, const unsigned char *data, int bytes, char *reason, int cap) {
            return static_cast<CKIpionManager *>(m)->PutSnapshot(slot, data, bytes, reason, cap);
        }};
    return version == api.version ? &api : NULL;
}
