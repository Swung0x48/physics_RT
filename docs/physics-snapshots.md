# Physics snapshots

A snapshot resumes the solver at a frame boundary in an existing physical
world. It includes the collision history that determines the next step.
Scripts, input, births and external controller logic belong to the host.

## Building blocks

All three blocks take one input pulse and an integer Slot, default 0.
The same number in another manager names an independent slot.

| Block | Success | Failure |
| --- | --- | --- |
| Save Physics Snapshot | Out, Bytes saved, empty Reason | Failed, Bytes 0, Reason |
| Load Physics Snapshot | Out, empty Reason | Failed, Reason |
| Free Physics Snapshot | Out, including an absent slot | |

Save replaces a slot only after capture succeeds. Load keeps it for reuse.
Free releases the bytes. Destroying the environment releases all slots.
A load can move CK entities, but scripts continue at the point of the call.
Run these blocks between simulation steps with the same bodies and surfaces.

## Calling the manager

Use the simulation thread with no outstanding cache references or callbacks
in flight. The slot calls in CKIpionManager.h and the version 1 table in
PhysicsSnapshotSlots.h share an implementation. Resolve PhysicsRT_GetSnapshotApi
and check the table size and version. The existing state API is independent.

| C++ entry | Table entry | Result |
| --- | --- | --- |
| SaveSnapshot | save | Byte count, zero on failure |
| CheckSnapshot | check | Strict read-only preflight |
| LoadSnapshot | load | Strict restore, including preflight |
| FreeSnapshot | free | Erase if present |
| TakeSnapshot | take | Size with a null buffer, otherwise copy the full record and return its size |
| PutSnapshot | put | Copy a nonempty record into a slot. Check or Load validates against the live world |

Check, Load and Put return nonzero on success. Reason buffers are optional
and include space for a terminator. Only use trusted bytes from a compatible
build. A slot number or a local record alone cannot identify a world across
processes, environment recreation or file versions.

Hosts keeping their own history can call CaptureSnapshot, CheckSnapshot and
RestoreSnapshot directly on buffers. This avoids an extra slot and copy.
SnapshotStrict rejects missing or incompatible bodies and unresolved edges.
Without it, inspect SnapshotReport for skipped records and incomplete contacts.
Bodies absent from a record need explicit handling by the host. The
SnapshotKeepUnknown flag retains their collision state. Without it they can
be left outside collision detection. Match body lifetimes before restoring.

A non-null SnapshotRemap requests transfer to another environment. Names
can be remapped or excluded, duplicate live names are matched by occurrence,
and the receiving host keeps its callback queue. SetSnapshotControllerAlias
supplies stable names for external controllers. The host must recreate them
and restore their state. PhysicsSnapshotState.h also exposes framing checks,
inspection, comparison, hashing and removal of the local environment identity.

## Record and restore order

Snapshot/Access.h is the single friend of the IVP classes used here. Four
protected bitfields carry collision type, synapse order, contact status and
the two-friction flag. The rest of the accessor covers list heads, links,
queues, clocks and private construction or destruction operations. Access
does not change IVP object layout.

Snapshot/Internal.h defines the records. Common.cpp uses one ordered field
traversal for reading and writing. ISVS is little endian. The writer emits
version 3 and the reader also accepts version 2 without collision groups.
The local environment address follows the magic and version. References
are indices in the same record. Polygon edges use offsets into a matching
compact surface. Balls use a shared edge. Capture.cpp indexes live objects by
name and entity ID, follows the collision trees in order and records the live
list order separately where it affects execution.

| State | Details that matter for continuation |
| --- | --- |
| Environment | Current and adjacent PSI times, time base, last event time, movement counters and random cursors |
| Core | Current and next orientation, transform, pending impulses, linear and angular speed, damping and sleep history, pinning, unit and controller order |
| Object | Entity world matrix, hull gradient and clock, ordered listeners, overlap element and adjacency |
| Collision | Watchers, recursive children, exact and invalid mindists, edge features, synapse order, recalculation freshness |
| Friction | Contact geometry and pressure, sliding and spring history, per-core information, ordered pairs, systems and energy |
| Units | Active and still membership, controller-to-core lists, movement state, optional per-unit countdown and pending revivals |
| Spatial index | Overlap tree root, node coordinates and levels, parents, ordered children and elements |
| Object cache | Every ring entry including unused payloads, owners, transform freshness and reuse cursor |
| Manager | Smoothing delta, movable list, pre-simulation callback descriptors, optional collision group flags and ball piece seed |

Restore.cpp first parses and checks the record, environment, physical objects,
surfaces, references, collision plan and callback descriptors. Strict mode
checks gravity. The live time factor remains in effect. A local callback
mismatch fails before mutation. Transient host callbacks are excluded.
Unsupported objects such as phantoms fail closed.

1. Suspend collision listeners, mark the manager as restoring and set the
   clock, random cursors and group flags. Advance the time code and invalidate
   old caches. A code identifies freshness and must never rewind.
2. Remove old friction systems, collision trees, overlap data and unit links.
   Restore core values and hull clocks directly. Teleporting a body would
   reset motion history and recalculate collisions.
3. Build units, then collision parents before their children. Watchers
   register both hulls without discovering new children. The record supplies
   those children in order. Ordinary simulation still searches immediately.
   Restore the
   overlap tree and hashes. Relink exact, invalid and per-object lists.
4. Reinsert hull listeners and scheduled events in reverse order because the
   minimum list inserts a new equal key ahead of an old one. Restore the PSI
   event in the same ordering as the other events.
5. Reconstruct friction contacts, pairs and systems. Write core state again
   after constructors have touched it. Restore controller order and revivals.
6. Restore movable membership and changed CK world matrices. Rewriting an
   identical matrix can round its local transform. Refill the cache ring,
   mapping fresh stamps to the new time code, then restore listeners.

Preflight cannot guarantee a successful rebuild. After failure during apply,
discard the damaged world or recover from a known good host checkpoint.
A best-effort repair of the event queue and units cannot recover lost contacts.

## Snapshots for the same world

A save for rollback or search goes back into the world it came from. For that
the record above is not needed. `CKIpionManager::m_Region` (`ivu_region.hxx` of
IVP) holds the memory of one world: all solver objects, and of this module the
callbacks, contact data, listeners, controllers, materials and the table of
bodies. `PhysicsWorldState` (`Snapshot/World.cpp`), which reCK2's snapshot
service calls, copies the region out and back to the same addresses, so nothing
is taken down or rebuilt. The next frame has the same contacts, caches, time
codes, queues and random state.

| Outside the region | What a restore does |
| --- | --- |
| Heads of the manager's lists and of the table of bodies, smoothed delta, time factor, ball piece seed | copied with the region |
| The local parameter of a block that points to its force, joint, spring, listener or contact data | set again where it differs, without running the block |
| Named collision surfaces | never written. A surface that a snapshot knows lives until the environment ends, also after its name was removed. A restore gives the names back |
| Scratch memory of a step, the list of environments, the default material, the surface shared by balls | nothing: empty between steps, or the same for the whole life of the environment |

Bodies, controllers and contacts made after the save need no release before
the copy. They own nothing outside the region and become free memory with it.
The time codes go back too, since everything that holds one lies in the region.

Such a snapshot is refused after the environment was replaced, and Save
refuses phantoms (buoyancy), as the record does. To compare two
of them that came about differently, `SameState` puts each in place, captures
the record, and puts the present back.

Code that calls IVP from outside this module's blocks and manager must say
whose memory it takes: `PhysicsScope scope(manager)`, or
`IVP_Region_Scope outside(NULL)` for memory of no world. Without either an
allocation ends the program with a message. A class whose objects are made with
`new` and belong to a world needs the line `IVP_POOLED`, unless a base has it.
