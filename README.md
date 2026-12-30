# physics_RT

Physics building blocks for the Virtools runtime. IVP supplies the numerical
and collision kernels. The module connects them to behavior execution, object
geometry and simulation timing.

Build the module from a recursive NeMo2 checkout. See
[building and checks](docs/building.md) for the integrated build, focused host
project and original-runtime validation. The [physics state interface](docs/physics-state.md)
describes the versioned API, and [verification](docs/verification.md) records the
scope of current checks and links to the historical reference results.

[Physics snapshots](docs/physics-snapshots.md) describes the three TT blocks,
local slots and direct C++ buffer operations.

The module and its fixtures are covered by [LICENSE](LICENSE). The solver
snapshot code adapted from BallanceMMO retains its [BSD notice](Snapshot/LICENSE).
IVP and its numerical dependency retain their own licenses.
