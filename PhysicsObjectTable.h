#ifndef PHYSICS_RT_PHYSICSOBJECTTABLE_H
#define PHYSICS_RT_PHYSICSOBJECTTABLE_H

#include "ivp_real_object.hxx"
#include "PhysicsContact.h"

class PhysicsObject
{
public:
    PhysicsObject() : m_RealObject(NULL), m_WorldScale(1.0f, 1.0f, 1.0f),
                      m_FrictionCount(0), m_FrictionTime(0),
                      m_ContactData(NULL) {}

    ~PhysicsObject()
    {
        if (m_ContactData)
        {
            delete m_ContactData;
            m_ContactData = NULL;
        }
    }

    IVP_Real_Object *m_RealObject;
    VxVector m_WorldScale;
    int m_FrictionCount;
    IVP_Time m_FrictionTime;
    PhysicsContactData *m_ContactData;
};

// The bodies by the ID of their entity, in the order of an XNHashTable<PhysicsObject, CK_ID>. All it holds lies in the
// region of its world, since contact data points to the bodies here: a copy of the region and of this object has both.
class PhysicsObjectTable
{
    struct Entry
    {
        IVP_POOLED
    public:
        CK_ID key;
        PhysicsObject object;
        Entry *next;
    };

public:
    class Iterator
    {
    public:
        PhysicsObject &operator*() const { return m_Entry->object; }
        const CK_ID &GetKey() const { return m_Entry->key; }
        bool operator==(const Iterator &it) const { return m_Entry == it.m_Entry; }
        bool operator!=(const Iterator &it) const { return m_Entry != it.m_Entry; }
        Iterator &operator++()
        {
            const int bucket = m_Table->Bucket(m_Entry->key);
            m_Entry = m_Entry->next ? m_Entry->next : m_Table->FirstFrom(bucket + 1);
            return *this;
        }

    private:
        friend class PhysicsObjectTable;
        Iterator(const PhysicsObjectTable *table, Entry *entry) : m_Table(table), m_Entry(entry) {}
        const PhysicsObjectTable *m_Table;
        Entry *m_Entry;
    };

    PhysicsObjectTable() : m_Buckets(NULL), m_BucketCount(16), m_Count(0) {}
    ~PhysicsObjectTable() { Clear(); }
    PhysicsObjectTable(const PhysicsObjectTable &) = delete;
    PhysicsObjectTable &operator=(const PhysicsObjectTable &) = delete;

    int Size() const { return m_Count; }
    Iterator Begin() const { return Iterator(this, FirstFrom(0)); }
    Iterator End() const { return Iterator(this, NULL); }
    Iterator Find(CK_ID key) const
    {
        Entry *entry = m_Count ? m_Buckets[Bucket(key)] : NULL;
        while (entry && entry->key != key)
            entry = entry->next;
        return Iterator(this, entry);
    }

    void Insert(CK_ID key, const PhysicsObject &object);
    void Remove(CK_ID key);
    void Clear();

private:
    int Bucket(CK_ID key) const { return (int)(key & (CK_ID)(m_BucketCount - 1)); }
    Entry *FirstFrom(int bucket) const
    {
        for (; m_Buckets && bucket < m_BucketCount; ++bucket)
            if (m_Buckets[bucket])
                return m_Buckets[bucket];
        return NULL;
    }
    void Grow();

    Entry **m_Buckets; // none while the table is empty
    int m_BucketCount; // a power of two that only grows
    int m_Count;
};

#endif // PHYSICS_RT_PHYSICSOBJECTTABLE_H
