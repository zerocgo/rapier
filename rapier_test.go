package rapier

import (
	"errors"
	"math"
	"os"
	"testing"

	scarf "github.com/ekesti/scarf/runtime"
)

func initTestLib(t testing.TB) {
	t.Helper()
	if p := os.Getenv("SCARF_TEST_LIB"); p != "" {
		SetDefaultOptions(scarf.WithPath(p))
		if err := Init(); err != nil {
			t.Fatalf("Init(%q): %v", p, err)
		}
		return
	}
	if err := Init(); err != nil {
		if os.Getenv("SCARF_REQUIRE_EMBEDDED") != "" {
			t.Fatalf("Init embedded library: %v", err)
		}
		t.Skipf("no embedded library and SCARF_TEST_LIB is unset: %v", err)
	}
}

func TestFallingBallRestsOnFloor(t *testing.T) {
	initTestLib(t)

	world := NewWorld(Vec2{X: 0, Y: -9.81})
	defer world.Close()

	floor := world.AddBody(DefaultFixedBody(0, -0.5))
	if _, err := world.AddCollider(floor, BoxCollider(10, 0.5)); err != nil {
		t.Fatalf("AddCollider floor: %v", err)
	}

	ball := world.AddBody(DefaultDynamicBody(0, 5))
	if _, err := world.AddCollider(ball, BallCollider(0.5)); err != nil {
		t.Fatalf("AddCollider ball: %v", err)
	}

	if got := world.BodyCount(); got != 2 {
		t.Fatalf("BodyCount = %d, want 2", got)
	}

	world.StepN(240)

	st, err := world.BodyState(ball)
	if err != nil {
		t.Fatalf("BodyState: %v", err)
	}
	if math.Abs(float64(st.Y-0.5)) > 0.05 {
		t.Fatalf("ball Y = %v, want ~0.5", st.Y)
	}
	if math.Abs(float64(st.Vy)) > 0.1 {
		t.Fatalf("ball Vy = %v, want ~0", st.Vy)
	}
}

func TestBounceWithRestitution(t *testing.T) {
	initTestLib(t)

	world := NewWorld(Vec2{X: 0, Y: -9.81})
	defer world.Close()

	floorDesc := BoxCollider(10, 0.5)
	floorDesc.Restitution = 0.9
	floor := world.AddBody(DefaultFixedBody(0, -0.5))
	if _, err := world.AddCollider(floor, floorDesc); err != nil {
		t.Fatalf("AddCollider floor: %v", err)
	}

	ballDesc := BallCollider(0.5)
	ballDesc.Restitution = 0.9
	ball := world.AddBody(DefaultDynamicBody(0, 3))
	if _, err := world.AddCollider(ball, ballDesc); err != nil {
		t.Fatalf("AddCollider ball: %v", err)
	}

	bounced := false
	for range 120 {
		world.Step()
		st, err := world.BodyState(ball)
		if err != nil {
			t.Fatalf("BodyState: %v", err)
		}
		if st.Vy > 1.0 {
			bounced = true
			break
		}
	}
	if !bounced {
		t.Fatalf("expected ball with restitution=0.9 to bounce upward")
	}
}

func TestImpulseVelocityCCDAndRayCast(t *testing.T) {
	initTestLib(t)

	world := NewWorld(Vec2{X: 0, Y: 0})
	defer world.Close()
	world.SetDt(1.0 / 60.0)
	world.SetGravity(Vec2{X: 0, Y: 0})

	wall := world.AddBody(DefaultFixedBody(5, 0))
	if _, err := world.AddCollider(wall, BoxCollider(1, 2)); err != nil {
		t.Fatalf("AddCollider wall: %v", err)
	}

	hit := world.CastRay(Vec2{X: 0, Y: 0}, Vec2{X: 1, Y: 0}, 20, true)
	if hit == nil {
		t.Fatalf("expected ray hit, got nil")
	}
	if hit.BodyIndex != wall.Index || hit.BodyGeneration != wall.Generation {
		t.Fatalf("hit body = (%d,%d), want (%d,%d)", hit.BodyIndex, hit.BodyGeneration, wall.Index, wall.Generation)
	}
	if math.Abs(float64(hit.Toi-4.0)) > 1e-4 {
		t.Fatalf("hit.Toi = %v, want 4.0", hit.Toi)
	}
	if math.Abs(float64(hit.X-4.0)) > 1e-4 || math.Abs(float64(hit.Y)) > 1e-4 {
		t.Fatalf("hit point = (%v, %v), want (4, 0)", hit.X, hit.Y)
	}
	if math.Abs(float64(hit.NormalX+1.0)) > 1e-4 || math.Abs(float64(hit.NormalY)) > 1e-4 {
		t.Fatalf("hit normal = (%v, %v), want (-1, 0)", hit.NormalX, hit.NormalY)
	}

	// Ray in opposite direction misses.
	if miss := world.CastRay(Vec2{X: 0, Y: 0}, Vec2{X: -1, Y: 0}, 20, true); miss != nil {
		t.Fatalf("expected nil ray miss, got %+v", *miss)
	}

	// Moving wall updates immediate raycast.
	if err := world.SetPosition(wall, Vec2{X: 8, Y: 0}, 0); err != nil {
		t.Fatalf("SetPosition: %v", err)
	}
	movedHit := world.CastRay(Vec2{X: 0, Y: 0}, Vec2{X: 1, Y: 0}, 20, true)
	if movedHit == nil || math.Abs(float64(movedHit.Toi-7.0)) > 1e-4 {
		t.Fatalf("moved ray hit = %+v, want Toi=7.0", movedHit)
	}

	// ApplyImpulse and SetCcdEnabled on dynamic body.
	mover := world.AddBody(DefaultDynamicBody(0, 0))
	if _, err := world.AddCollider(mover, ColliderDesc{
		Shape:    ShapeCapsuleY{HalfHeight: 0.5, Radius: 0.25},
		Density:  1,
		Friction: 0.5,
	}); err != nil {
		t.Fatalf("AddCollider capsule: %v", err)
	}
	if err := world.SetCcdEnabled(mover, true); err != nil {
		t.Fatalf("SetCcdEnabled: %v", err)
	}
	if err := world.ApplyImpulse(mover, Vec2{X: 10, Y: 0}); err != nil {
		t.Fatalf("ApplyImpulse: %v", err)
	}
	world.StepN(10)

	st, err := world.BodyState(mover)
	if err != nil {
		t.Fatalf("BodyState mover: %v", err)
	}
	if st.X <= 0.5 || st.Vx <= 0 {
		t.Fatalf("mover after impulse = %+v, want X > 0.5 and Vx > 0", st)
	}

	// SetLinvel overrides velocity cleanly.
	if err := world.SetLinvel(mover, Vec2{X: 0, Y: 5}); err != nil {
		t.Fatalf("SetLinvel: %v", err)
	}
	world.Step()
	st, err = world.BodyState(mover)
	if err != nil {
		t.Fatalf("BodyState after SetLinvel: %v", err)
	}
	if math.Abs(float64(st.Vy-5.0)) > 1e-3 {
		t.Fatalf("mover Vy = %v, want 5.0", st.Vy)
	}
}

func TestCollisionSensorAndContactForceEvents(t *testing.T) {
	initTestLib(t)

	world := NewWorld(Vec2{X: 0, Y: -9.81})
	defer world.Close()

	floor := world.AddBody(DefaultFixedBody(0, -0.5))
	floorDesc := BoxCollider(10, 0.5)
	floorDesc.EnableCollisionEvents = true
	floorDesc.EnableContactForceEvents = true
	floorCol, err := world.AddCollider(floor, floorDesc)
	if err != nil {
		t.Fatalf("AddCollider floor: %v", err)
	}

	sensorBody := world.AddBody(DefaultFixedBody(0, 2))
	sensorCol, err := world.AddCollider(sensorBody, SensorBox(2, 0.5))
	if err != nil {
		t.Fatalf("AddCollider sensor: %v", err)
	}

	ball := world.AddBody(DefaultDynamicBody(0, 4))
	ballDesc := BallCollider(0.5)
	ballDesc.EnableCollisionEvents = true
	ballDesc.EnableContactForceEvents = true
	ballCol, err := world.AddCollider(ball, ballDesc)
	if err != nil {
		t.Fatalf("AddCollider ball: %v", err)
	}

	world.StepN(180)

	events := world.DrainCollisionEvents()
	var sawSensorStart, sawSensorStop, sawSolidStart bool
	matchesPair := func(ev CollisionEvent, a, b ColliderHandle) bool {
		return (ev.Collider1Index == a.Index && ev.Collider1Generation == a.Generation &&
			ev.Collider2Index == b.Index && ev.Collider2Generation == b.Generation) ||
			(ev.Collider1Index == b.Index && ev.Collider1Generation == b.Generation &&
				ev.Collider2Index == a.Index && ev.Collider2Generation == a.Generation)
	}
	for _, ev := range events {
		if matchesPair(ev, sensorCol, ballCol) && ev.IsSensor {
			if ev.Started {
				sawSensorStart = true
			} else {
				sawSensorStop = true
			}
		}
		if matchesPair(ev, floorCol, ballCol) && !ev.IsSensor && ev.Started {
			sawSolidStart = true
		}
	}
	if !sawSensorStart || !sawSensorStop {
		t.Fatalf("expected sensor start & stop events, got start=%v stop=%v (all=%+v)", sawSensorStart, sawSensorStop, events)
	}
	if !sawSolidStart {
		t.Fatalf("expected solid collision start event between ball and floor, got %+v", events)
	}
	if again := world.DrainCollisionEvents(); len(again) != 0 {
		t.Fatalf("expected drained collision events to be empty, got %d", len(again))
	}

	forces := world.DrainContactForceEvents()
	var sawForce bool
	for _, ev := range forces {
		if ev.TotalForceMagnitude > 0 && ev.MaxForceMagnitude > 0 {
			sawForce = true
			break
		}
	}
	if !sawForce {
		t.Fatalf("expected positive contact force event, got %+v", forces)
	}
	if again := world.DrainContactForceEvents(); len(again) != 0 {
		t.Fatalf("expected drained contact force events to be empty, got %d", len(again))
	}
}

func TestJointsKeepBodiesConnected(t *testing.T) {
	initTestLib(t)

	world := NewWorld(Vec2{X: 0, Y: -9.81})
	defer world.Close()

	// Revolute joint: pendulum stays at ~2.0 radius from pivot.
	pivot := world.AddBody(DefaultFixedBody(0, 5))
	bob := world.AddBody(DefaultDynamicBody(2, 5))
	if _, err := world.AddCollider(bob, BallCollider(0.5)); err != nil {
		t.Fatalf("AddCollider bob: %v", err)
	}
	revJoint, err := world.AddRevoluteJoint(pivot, bob, Vec2{X: 0, Y: 0}, Vec2{X: -2, Y: 0})
	if err != nil {
		t.Fatalf("AddRevoluteJoint: %v", err)
	}

	// Fixed joint: welded body stays attached at offset (0, -2).
	welded := world.AddBody(DefaultDynamicBody(0, 3))
	if _, err := world.AddCollider(welded, BallCollider(0.4)); err != nil {
		t.Fatalf("AddCollider welded: %v", err)
	}
	if _, err := world.AddFixedJoint(pivot, welded, Vec2{X: 0, Y: -2}, Vec2{X: 0, Y: 0}); err != nil {
		t.Fatalf("AddFixedJoint: %v", err)
	}

	// Prismatic joint: slider constrained vertically within [-1, 1] of pivot.
	slider := world.AddBody(DefaultDynamicBody(0, 5))
	if _, err := world.AddCollider(slider, BallCollider(0.3)); err != nil {
		t.Fatalf("AddCollider slider: %v", err)
	}
	if _, err := world.AddPrismaticJoint(pivot, slider, Vec2{X: 0, Y: 1}, Vec2{X: 0, Y: 0}, Vec2{X: 0, Y: 0}, -1, 1); err != nil {
		t.Fatalf("AddPrismaticJoint: %v", err)
	}

	// Spring joint: suspended body remains well above free-fall.
	springAnchor := world.AddBody(DefaultFixedBody(6, 5))
	springBob := world.AddBody(DefaultDynamicBody(6, 3))
	if _, err := world.AddCollider(springBob, BallCollider(0.5)); err != nil {
		t.Fatalf("AddCollider springBob: %v", err)
	}
	if _, err := world.AddSpringJoint(springAnchor, springBob, 2.0, 60.0, 6.0, Vec2{X: 0, Y: 0}, Vec2{X: 0, Y: 0}); err != nil {
		t.Fatalf("AddSpringJoint: %v", err)
	}

	world.StepN(90)

	bobSt, err := world.BodyState(bob)
	if err != nil {
		t.Fatalf("BodyState bob: %v", err)
	}
	dist := math.Hypot(float64(bobSt.X), float64(bobSt.Y-5))
	if math.Abs(dist-2.0) > 0.2 {
		t.Fatalf("revolute pendulum distance = %v, want ~2.0", dist)
	}

	weldedSt, err := world.BodyState(welded)
	if err != nil {
		t.Fatalf("BodyState welded: %v", err)
	}
	if math.Abs(float64(weldedSt.Y-3.0)) > 0.1 {
		t.Fatalf("fixed joint body Y = %v, want ~3.0", weldedSt.Y)
	}

	sliderSt, err := world.BodyState(slider)
	if err != nil {
		t.Fatalf("BodyState slider: %v", err)
	}
	if sliderSt.Y < 3.85 || sliderSt.Y > 6.15 {
		t.Fatalf("prismatic slider Y = %v, want within [4, 6]", sliderSt.Y)
	}

	springSt, err := world.BodyState(springBob)
	if err != nil {
		t.Fatalf("BodyState springBob: %v", err)
	}
	if springSt.Y < 1.5 {
		t.Fatalf("spring joint body Y = %v, expected suspension above free-fall", springSt.Y)
	}

	// Removing revolute joint lets bob detach and second remove yields InvalidJoint.
	if err := world.RemoveJoint(revJoint, true); err != nil {
		t.Fatalf("RemoveJoint: %v", err)
	}
	var invalidJoint RapierErrorInvalidJoint
	if err := world.RemoveJoint(revJoint, true); !errors.As(err, &invalidJoint) {
		t.Fatalf("expected RapierErrorInvalidJoint on second remove, got %T (%v)", err, err)
	}
}

func TestCollisionGroupsShapesAndSpatialQueries(t *testing.T) {
	initTestLib(t)

	world := NewWorld(Vec2{X: 0, Y: -9.81})
	defer world.Close()

	const (
		layer1 uint32 = 1 << 0
		layer2 uint32 = 1 << 1
	)

	// Floor belongs to layer 2 and only collides with layer 2.
	floor := world.AddBody(DefaultFixedBody(0, 0))
	floorDesc := BoxCollider(10, 0.5)
	floorDesc.Membership = layer2
	floorDesc.Filter = layer2
	floorCol, err := world.AddCollider(floor, floorDesc)
	if err != nil {
		t.Fatalf("AddCollider floor: %v", err)
	}

	// Ball on layer 1 passes straight through layer 2 floor.
	ghost := world.AddBody(DefaultDynamicBody(0, 2))
	ghostDesc := BallCollider(0.5)
	ghostDesc.Membership = layer1
	ghostDesc.Filter = layer1
	if _, err := world.AddCollider(ghost, ghostDesc); err != nil {
		t.Fatalf("AddCollider ghost: %v", err)
	}

	// ConvexPolygon on layer 2 rests on the layer 2 floor.
	poly := world.AddBody(DefaultDynamicBody(3, 3))
	polyDesc := ConvexPolygonCollider([]Vec2{
		{X: -0.5, Y: -0.5},
		{X: 0.5, Y: -0.5},
		{X: 0, Y: 0.5},
	})
	polyDesc.Membership = layer2
	polyDesc.Filter = layer2
	if _, err := world.AddCollider(poly, polyDesc); err != nil {
		t.Fatalf("AddCollider poly: %v", err)
	}

	// Segment and Polyline colliders build and register cleanly.
	segBody := world.AddBody(DefaultFixedBody(-6, 0))
	if _, err := world.AddCollider(segBody, SegmentCollider(Vec2{X: 0, Y: -2}, Vec2{X: 0, Y: 2})); err != nil {
		t.Fatalf("AddCollider segment: %v", err)
	}
	ringBody := world.AddBody(DefaultFixedBody(8, 5))
	if _, err := world.AddCollider(ringBody, PolylineCollider([]Vec2{
		{X: -1, Y: -1},
		{X: 1, Y: -1},
		{X: 0, Y: 1},
	}, true)); err != nil {
		t.Fatalf("AddCollider polyline: %v", err)
	}

	// IntersectionsWithPoint finds floor at origin.
	pointHits := world.IntersectionsWithPoint(Vec2{X: 0, Y: 0})
	foundFloor := false
	for _, ch := range pointHits {
		if ch == floorCol {
			foundFloor = true
			break
		}
	}
	if !foundFloor {
		t.Fatalf("IntersectionsWithPoint(0,0) = %+v, want floor collider %+v", pointHits, floorCol)
	}

	// CastShape sweeps a radius-0.5 ball downward from y=5 to hit floor top at y=0.5 (toi = 4.0).
	cast := world.CastShape(ShapeBall{Radius: 0.5}, Vec2{X: -3, Y: 5}, 0, Vec2{X: 0, Y: -1}, 10)
	if cast == nil {
		t.Fatalf("expected CastShape hit, got nil")
	}
	if cast.BodyIndex != floor.Index || cast.BodyGeneration != floor.Generation {
		t.Fatalf("CastShape body = (%d,%d), want (%d,%d)", cast.BodyIndex, cast.BodyGeneration, floor.Index, floor.Generation)
	}
	if math.Abs(float64(cast.Toi-4.0)) > 1e-3 {
		t.Fatalf("CastShape Toi = %v, want 4.0", cast.Toi)
	}
	if math.Abs(float64(cast.NormalY-1.0)) > 1e-3 {
		t.Fatalf("CastShape NormalY = %v, want 1.0", cast.NormalY)
	}

	world.StepN(120)

	ghostSt, err := world.BodyState(ghost)
	if err != nil {
		t.Fatalf("BodyState ghost: %v", err)
	}
	if ghostSt.Y > -2.0 {
		t.Fatalf("layer 1 ball should fall through layer 2 floor, got Y=%v", ghostSt.Y)
	}

	polySt, err := world.BodyState(poly)
	if err != nil {
		t.Fatalf("BodyState poly: %v", err)
	}
	if polySt.Y < 0.4 || polySt.Y > 1.5 {
		t.Fatalf("layer 2 convex polygon should rest on floor, got Y=%v", polySt.Y)
	}
}

func TestBatchBodyStatesAndTypedErrors(t *testing.T) {
	initTestLib(t)

	world := NewWorld(Vec2{X: 0, Y: -9.81})
	defer world.Close()

	b1 := world.AddBody(DefaultDynamicBody(-2, 4))
	b2 := world.AddBody(DefaultDynamicBody(2, 6))
	if _, err := world.AddCollider(b1, BallCollider(0.5)); err != nil {
		t.Fatalf("AddCollider b1: %v", err)
	}
	if _, err := world.AddCollider(b2, BallCollider(0.5)); err != nil {
		t.Fatalf("AddCollider b2: %v", err)
	}
	world.StepN(30)

	handles := []BodyHandle{b1, b2}

	// BufferTooSmall typed error.
	_, err := world.BodyStatesInto(handles, make([]BodyState, 1))
	var tooSmall RapierErrorBufferTooSmall
	if !errors.As(err, &tooSmall) || tooSmall.Need != 2 || tooSmall.Got != 1 {
		t.Fatalf("expected RapierErrorBufferTooSmall{Need:2, Got:1}, got %T (%v)", err, err)
	}

	// Zero-copy batch read into caller-allocated slice.
	states := make([]BodyState, len(handles))
	n, err := world.BodyStatesInto(handles, states)
	if err != nil {
		t.Fatalf("BodyStatesInto: %v", err)
	}
	if n != 2 {
		t.Fatalf("BodyStatesInto n = %d, want 2", n)
	}
	if states[0].Index != b1.Index || states[0].Y >= 4 || states[1].Index != b2.Index || states[1].Y >= 6 {
		t.Fatalf("unexpected batch states: %+v", states)
	}

	// Invalid shape typed error.
	_, err = world.AddCollider(b1, BallCollider(0))
	var invalidShape RapierErrorInvalidShape
	if !errors.As(err, &invalidShape) {
		t.Fatalf("expected RapierErrorInvalidShape, got %T (%v)", err, err)
	}

	// Remove body and verify InvalidBody typed error.
	if err := world.RemoveBody(b1); err != nil {
		t.Fatalf("RemoveBody: %v", err)
	}
	if got := world.BodyCount(); got != 1 {
		t.Fatalf("BodyCount = %d, want 1", got)
	}
	_, err = world.BodyState(b1)
	var invalidBody RapierErrorInvalidBody
	if !errors.As(err, &invalidBody) {
		t.Fatalf("expected RapierErrorInvalidBody, got %T (%v)", err, err)
	}
	if err := world.RemoveBody(b1); !errors.As(err, &invalidBody) {
		t.Fatalf("expected RapierErrorInvalidBody on second remove, got %T (%v)", err, err)
	}
}
