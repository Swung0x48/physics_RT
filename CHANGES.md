# physics_RT for reCK2

`reck2/pending` lets reCK2 reuse collision geometry and resume physics during replay and rollback. It holds all of doyaGu/physics_RT `main` up to [`475c6c2`](https://github.com/doyaGu/physics_RT/commit/475c6c2) (2026-12-31) and the changes below. Our understanding is that upstream focuses on matching the original game. Extra host APIs and building blocks stay here.

| Change | Use and effect on game results | Upstream status |
| --- | --- | --- |
| World snapshots | For the world they come from, snapshots are the bytes of its memory (`IVP_Region`) with the heads of the manager's lists and the pointers that blocks hold. A restore copies them back and rebuilds nothing. Everything of a world is allocated in its region, and every block and manager entry opens a `PhysicsScope`. The table of bodies is a class of its own that lies there, in the order of the hash table it replaces. The definitions of the blocks' states are shared with callers. In the portable record bodies may share a name, and the entity ID tells them apart, also when only one of them is left in the world. Named surfaces stay outside. One that a snapshot knows lives until the environment ends, and `AddCollisionSurface` returns it when it comes again. Results do not change. | Local integration. |
| Hull provider | If a surface name is new, a host can reuse a compiled hull. Matching data preserves geometry and the precision change of a fresh build. The vertex copy works with the original SDK. | [#4](https://github.com/doyaGu/physics_RT/pull/4) merged, then removed on 2026-12-29. |
| SDK import boundary | `PhysicsSDK.h` declares the classes of CK2 as imported when physics_RT is a DLL, as in the BallanceMMO client. Static builds do not change. | Upstream removed it in `475c6c2` on 2026-12-31. |
| Lookup timing | Hosts can skip clock reads outside profiling. Only timing fields stop updating. Counts, logging and lookup results stay the same. | We closed [#6](https://github.com/doyaGu/physics_RT/pull/6) on 2026-12-30 because it adds a switch. |
| Convex cache | An optional cache lets a manager precompute and reuse identical hulls across names. Each surface gets its own copy with the same geometry. | We closed [#7](https://github.com/doyaGu/physics_RT/pull/7) on 2026-12-30 because it adds an API for faster loading. |
| Solver snapshots | Manager calls and `PhysicsRT_GetSnapshotApi` save, check and restore solver state between frames. Rollback can resume with the same contacts, event order and random state. | New functionality absent from the original game. |
| IVP dependency | We pin `Swung0x48/source-physics` at `028d745` for the memory of a world, snapshot access, contact order checks and cached hull precision. | This build needs the downstream snapshot accessor. |
| Snapshot blocks | Save, Load and Free Physics Snapshot expose slots to scripts. Loading rewinds physics while the script continues from the call. | These three blocks did not exist in the original game. |
| Named surfaces | A host restoring a world can release a single named collision surface and its owned geometry without clearing the rest. | Downstream snapshot support. |
| Handles for values | Physicalize reads its two names through `CKReadInput` of CKBuildingBlocks' `CKLent.h`. Nothing computes differently. At a merge, take upstream's version of these lines and run `python tools/lent-addresses/convert.py FOLDER` of reCK2 on this folder again. Then repair what the compiler still refuses. | Kept here for reCK2. |

Conversions, time smoothing and vertex scaling use the `VxScalar` expressions of VxMath `a3d3c20` or newer.

## Upstream changes missing here

Upstream removed the hull provider and its test in `72a9014`. The merge keeps both. It removed `PhysicsSDK.h` in `475c6c2`. That header makes a shared `physics_RT` import the classes of CK2. Without it the DLL defines and exports copies of them, and `physics_rt_module_tests` fails. It is back as a revert. Nothing else is missing.
