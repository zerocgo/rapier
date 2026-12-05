package rapier

import "testing"

func buildBenchWorld(b *testing.B, count int) (*World, []BodyHandle) {
	b.Helper()
	world := NewWorld(Vec2{X: 0, Y: -9.81})

	floor := world.AddBody(DefaultFixedBody(0, -1))
	if _, err := world.AddCollider(floor, BoxCollider(50, 1)); err != nil {
		world.Close()
		b.Fatalf("AddCollider floor: %v", err)
	}

	handles := make([]BodyHandle, 0, count)
	for i := range count {
		col := float32(i%10) - 4.5
		row := float32(i/10) + 1.0
		body := world.AddBody(DefaultDynamicBody(col*1.2, row*1.2))
		if _, err := world.AddCollider(body, BallCollider(0.45)); err != nil {
			world.Close()
			b.Fatalf("AddCollider ball: %v", err)
		}
		handles = append(handles, body)
	}
	return world, handles
}

func BenchmarkStep100BodiesAndReadStatesInto(b *testing.B) {
	initTestLib(b)
	world, handles := buildBenchWorld(b, 100)
	defer world.Close()

	states := make([]BodyState, len(handles))
	b.ResetTimer()
	for b.Loop() {
		world.Step()
		if _, err := world.BodyStatesInto(handles, states); err != nil {
			b.Fatalf("BodyStatesInto: %v", err)
		}
	}
}

func BenchmarkStepN60_100Bodies(b *testing.B) {
	initTestLib(b)
	world, _ := buildBenchWorld(b, 100)
	defer world.Close()

	b.ResetTimer()
	for b.Loop() {
		world.StepN(60)
	}
}

func BenchmarkCastRay100Bodies(b *testing.B) {
	initTestLib(b)
	world, _ := buildBenchWorld(b, 100)
	defer world.Close()
	world.Step()

	origin := Vec2{X: -20, Y: 3}
	dir := Vec2{X: 1, Y: 0}
	b.ResetTimer()
	for b.Loop() {
		_ = world.CastRay(origin, dir, 50, true)
	}
}
