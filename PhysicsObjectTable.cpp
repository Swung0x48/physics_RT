#include "PhysicsSDK.h"
#include "PhysicsObjectTable.h"

void PhysicsObjectTable::Insert(CK_ID key, const PhysicsObject &object)
{
    Iterator it = Find(key);
    if (it != End())
    {
        *it = object;
        return;
    }
    if (!m_Buckets)
        m_Buckets = (Entry **)p_calloc(m_BucketCount, sizeof(Entry *));
    if (m_Count >= m_BucketCount * 3 / 4)
        Grow();
    Entry *&first = m_Buckets[Bucket(key)];
    Entry *entry = new Entry;
    entry->key = key;
    entry->object = object;
    entry->next = first;
    first = entry;
    ++m_Count;
}

void PhysicsObjectTable::Remove(CK_ID key)
{
    if (!m_Count)
        return;
    for (Entry **at = &m_Buckets[Bucket(key)]; *at; at = &(*at)->next)
        if ((*at)->key == key)
        {
            Entry *entry = *at;
            *at = entry->next;
            --m_Count;
            delete entry;
            return;
        }
}

void PhysicsObjectTable::Clear()
{
    for (int i = 0; m_Buckets && i < m_BucketCount; ++i)
        while (Entry *entry = m_Buckets[i])
        {
            m_Buckets[i] = entry->next;
            --m_Count;
            delete entry;
        }
    P_FREE(m_Buckets);
}

void PhysicsObjectTable::Grow()
{
    Entry **old = m_Buckets;
    const int count = m_BucketCount;
    m_BucketCount = count * 2;
    m_Buckets = (Entry **)p_calloc(m_BucketCount, sizeof(Entry *));
    for (int i = 0; i < count; ++i)
        while (Entry *entry = old[i])
        {
            old[i] = entry->next;
            Entry *&first = m_Buckets[Bucket(entry->key)];
            entry->next = first;
            first = entry;
        }
    P_FREE(old);
}
