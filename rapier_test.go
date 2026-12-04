package rapier

import (
	"errors"
	"math"
	"os"
	"path/filepath"
	"testing"

	scarf "github.com/ekesti/scarf/runtime"
)

func testLibPath(t testing.TB) string {
	t.Helper()
	if p := os.Getenv("SCARF_TEST_LIB"); p != "" {
		return p
	}
	return filepath.Join("target", "release", scarf.PlatformLibFilename(DefaultLibName))
}

func initDefaultForTest(t testing.TB) {
	t.Helper()
	SetDefaultOptions(scarf.WithPath(testLibPath(t)))
	if err := Init(); err != nil {
		t.Fatalf("Init: %v", err)
	}
}

func TestFallingBallRestsOnFloor(t *testing.T) {
	initDefaultForTest(t)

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
	initDefaultForTest(t)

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

func TestImpulseVelocityAndRayCast(t *testing.T) {
	initDefaultForTest(t)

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

	// ApplyImpulse accelerates dynamic body.
	mover := world.AddBody(DefaultDynamicBody(0, 0))
	if _, err := world.AddCollider(mover, ColliderDesc{
		Shape:    ShapeCapsuleY{HalfHeight: 0.5, Radius: 0.25},
		Density:  1,
		Friction: 0.5,
	}); err != nil {
		t.Fatalf("AddCollider capsule: %v", err)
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

func TestBatchBodyStatesAndTypedErrors(t *testing.T) {
	initDefaultForTest(t)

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
