package rapier

// DefaultDynamicBody returns a RigidBodyDesc for a dynamic body at (x, y)
// with unit gravity scale and zero initial velocity and damping.
func DefaultDynamicBody(x, y float32) RigidBodyDesc {
	return RigidBodyDesc{
		BodyType:     BodyTypeDynamic{},
		Position:     Vec2{X: x, Y: y},
		GravityScale: 1,
	}
}

// DefaultFixedBody returns a RigidBodyDesc for an immovable fixed body at (x, y).
func DefaultFixedBody(x, y float32) RigidBodyDesc {
	return RigidBodyDesc{
		BodyType:     BodyTypeFixed{},
		Position:     Vec2{X: x, Y: y},
		GravityScale: 1,
	}
}

// BallCollider returns a ColliderDesc for a circle collider with unit density
// and default friction (0.5).
func BallCollider(radius float32) ColliderDesc {
	return ColliderDesc{
		Shape:    ShapeBall{Radius: radius},
		Density:  1,
		Friction: 0.5,
	}
}

// BoxCollider returns a ColliderDesc for a box collider with the given half
// extents, unit density, and default friction (0.5).
func BoxCollider(halfW, halfH float32) ColliderDesc {
	return ColliderDesc{
		Shape: ShapeCuboid{
			HalfWidth:  halfW,
			HalfHeight: halfH,
		},
		Density:  1,
		Friction: 0.5,
	}
}
