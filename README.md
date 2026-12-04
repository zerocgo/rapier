### rapier

[![CI](https://github.com/zerocgo/rapier/actions/workflows/ci.yml/badge.svg)](https://github.com/zerocgo/rapier/actions/workflows/ci.yml)
[![Go Reference](https://pkg.go.dev/badge/github.com/zerocgo/rapier.svg)](https://pkg.go.dev/github.com/zerocgo/rapier)

Zero-`cgo` Go bindings for [`rapier2d`](https://rapier.rs/) powered by [`scarf`](https://github.com/ekesti/scarf).

Simulates 2D rigid-body physics, collisions, impulses, and raycasts with `CGO_ENABLED=0` across 64-bit `linux`, `darwin`, and `windows` (`amd64` and `arm64`).

#### Usage

```sh
go get github.com/zerocgo/rapier
```

```go
world := rapier.NewWorld(rapier.Vec2{X: 0, Y: -9.81})
defer world.Close()

floor := world.AddBody(rapier.DefaultFixedBody(0, -0.5))
_, _ = world.AddCollider(floor, rapier.BoxCollider(10, 0.5))

ball := world.AddBody(rapier.DefaultDynamicBody(0, 5))
_, _ = world.AddCollider(ball, rapier.BallCollider(0.5))

// Run multiple substeps in a single FFI call:
world.StepN(120)

state, err := world.BodyState(ball)
if err != nil {
	log.Fatal(err)
}
fmt.Printf("ball position: (%.2f, %.2f)\n", state.X, state.Y)
```

For zero-copy per-frame transform sync, pass pre-allocated `[]BodyHandle` and `[]BodyState` slices to `world.BodyStatesInto(handles, out)` to read all body poses and velocities in one FFI call without heap allocations.

### License

[MIT](LICENSE). Made by [Ray](https://github.com/so1ve) & [Ekesti Labs](https://github.com/ekesti) with ♥️
