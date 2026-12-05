### rapier

[![CI](https://github.com/zerocgo/rapier/actions/workflows/ci.yml/badge.svg)](https://github.com/zerocgo/rapier/actions/workflows/ci.yml)
[![Go Reference](https://pkg.go.dev/badge/github.com/zerocgo/rapier.svg)](https://pkg.go.dev/github.com/zerocgo/rapier)

Zero-`cgo` Go bindings for [`rapier2d`](https://rapier.rs/) powered by [`scarf`](https://github.com/ekesti/scarf).

Simulates 2D rigid-body physics, collisions, sensors, contact forces, joints, collision layers, complex shapes, impulses, CCD, raycasts, and shape casts with `CGO_ENABLED=0` across 64-bit `linux`, `darwin`, and `windows` (`amd64` and `arm64`).

#### Features

- **Bodies & Colliders**: Dynamic (`BodyTypeDynamic`), fixed (`BodyTypeFixed`), and kinematic rigid bodies; ball, cuboid, capsule, convex polygon, polyline, and segment shapes; per-collider collision group bitmasks (`Membership`, `Filter`) and continuous collision detection (`SetCcdEnabled`).
- **Events**: Collision start/stop events (including sensor trigger zones via `SensorBox`/`SensorBall`) via `DrainCollisionEvents`, and contact force magnitudes via `DrainContactForceEvents`.
- **Joints**: Revolute (`AddRevoluteJoint`), fixed (`AddFixedJoint`), prismatic with limits (`AddPrismaticJoint`), and spring (`AddSpringJoint`) joints with `RemoveJoint`.
- **Spatial Queries**: `CastRay`, `CastShape`, and `IntersectionsWithPoint`.
- **Zero-Copy Batch Sync**: `BodyStatesInto` reads all body transforms and velocities into a pre-allocated slice in a single FFI call.

#### Usage

```sh
go get github.com/zerocgo/rapier
```

```go
world := rapier.NewWorld(rapier.Vec2{X: 0, Y: -9.81})
defer world.Close()

floor := world.AddBody(rapier.DefaultFixedBody(0, -0.5))
floorDesc := rapier.BoxCollider(10, 0.5)
floorDesc.EnableCollisionEvents = true
floorDesc.EnableContactForceEvents = true
_, _ = world.AddCollider(floor, floorDesc)

sensor := world.AddBody(rapier.DefaultFixedBody(0, 2))
_, _ = world.AddCollider(sensor, rapier.SensorBox(2, 0.5))

ball := world.AddBody(rapier.DefaultDynamicBody(0, 5))
ballDesc := rapier.BallCollider(0.5)
ballDesc.EnableCollisionEvents = true
_, _ = world.AddCollider(ball, ballDesc)

// Run multiple substeps in a single FFI call:
world.StepN(120)

for _, ev := range world.DrainCollisionEvents() {
	fmt.Printf("collision started=%v sensor=%v\n", ev.Started, ev.IsSensor)
}

state, err := world.BodyState(ball)
if err != nil {
	log.Fatal(err)
}
fmt.Printf("ball position: (%.2f, %.2f)\n", state.X, state.Y)
```

For zero-copy per-frame transform sync, pass pre-allocated `[]BodyHandle` and `[]BodyState` slices to `world.BodyStatesInto(handles, out)` to read all body poses and velocities in one FFI call without heap allocations.

#### Benchmarks

Measured on Linux `amd64` (Ryzen 7 PRO 8840HS, Go 1.27.3 `CGO_ENABLED=0`, 100 dynamic ball rigid bodies + static floor, release `cdylib` with `lto = "fat"`, reproducible via `just bench`):

| Workload | Time/op | Go Heap Allocs |
| --- | ---: | ---: |
| `Step()` + `BodyStatesInto` (100 bodies) | `1.66 µs` | `0 B` (`0 allocs`) |
| `StepN(60)` (1 second at 60 Hz, 100 bodies) | `55.6 µs` | `0 B` (`0 allocs`) |
| `CastRay` across 100 colliders | `133 ns` | `0 B` (`0 allocs`) |

### License

[MIT](LICENSE). Made by [Ray](https://github.com/so1ve) & [Ekesti Labs](https://github.com/ekesti) with ♥️
