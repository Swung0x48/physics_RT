# physics_RT for reCK2

`reck2/pending` lets reCK2 reuse collision geometry and resume physics during replay and rollback. We compared it with doyaGu/physics_RT `main` at [`4949f07c8055`](https://github.com/doyaGu/physics_RT/commit/4949f07c80558038270754be7052c562c8d319df) on 2026-12-30. Our understanding is that upstream focuses on matching the original game. Extra host APIs and building blocks stay here.

| Change | Use and effect on game results | Upstream status |
| --- | --- | --- |
| World snapshots | Provide body and controller records with the solver image. Capture cached geometry by name, label force controllers on request and share the behavior state definitions with callers. Bodies may share a name. The entity ID tells them apart. Compare named surfaces only after one was added or removed, and list the controller blocks once per edit of the scripts. | Local integration. |
| Hull provider | If a surface name is new, a host can reuse a compiled hull. Matching data preserves geometry and the precision change of a fresh build. The vertex copy works with the original SDK. | [#4](https://github.com/doyaGu/physics_RT/pull/4) merged, then removed on 2026-12-29. |
| Physicalize | Read only the first integer of an old vector when counting concave meshes. This prevents an overwrite while keeping the game's count. | [#5](https://github.com/doyaGu/physics_RT/pull/5) is under review upstream. |
| Lookup timing | Hosts can skip clock reads outside profiling. Only timing fields stop updating. Counts, logging and lookup results stay the same. | We closed [#6](https://github.com/doyaGu/physics_RT/pull/6) on 2026-12-30 because it adds a switch. |
| Convex cache | An optional cache lets a manager precompute and reuse identical hulls across names. Each surface gets its own copy with the same geometry. | We closed [#7](https://github.com/doyaGu/physics_RT/pull/7) on 2026-12-30 because it adds an API for faster loading. |
| Solver snapshots | Manager calls and `PhysicsRT_GetSnapshotApi` save, check and restore solver state between frames. Rollback can resume with the same contacts, event order and random state. | New functionality absent from the original game. |
| IVP dependency | We pin `Swung0x48/source-physics` at `10ec3d2` for snapshot access, contact order checks and cached hull precision. Its triangle normal fix can change contact timing. | This build needs the downstream snapshot accessor. |
| Snapshot blocks | Save, Load and Free Physics Snapshot expose slots to scripts. Loading rewinds physics while the script continues from the call. | These three blocks did not exist in the original game. |
| Named surfaces | A host restoring a world can release a single named collision surface and its owned geometry without clearing the rest. | Downstream snapshot support. |

## Upstream changes missing here

Upstream builds hulls directly for new surface names and pins IVP at `bb6df90`. It uses newer VxScalar expressions for conversions, time smoothing and vertex scaling, and uses explicit types and named callbacks for its separate timeline snapshots.
