package rapier

// DefaultDynamicBody returns a RigidBodyDesc for a dynamic body at (x, y)
// with unit gravity scale and zero initial velocity and damping.
func DefaultDynamicBody(x, y float32) RigidBodyDesc {
	return RigidBodyDesc{
		BodyType:     BodyTypeDynamic,
		Position:     Vec2{X: x, Y: y},
		GravityScale: 1,
	}
}

// DefaultFixedBody returns a RigidBodyDesc for an immovable fixed body at (x, y).
func DefaultFixedBody(x, y float32) RigidBodyDesc {
	return RigidBodyDesc{
		BodyType:     BodyTypeFixed,
		Position:     Vec2{X: x, Y: y},
		GravityScale: 1,
	}
}

// DefaultKinematicBody returns a RigidBodyDesc for a position-based kinematic
// body at (x, y).
func DefaultKinematicBody(x, y float32) RigidBodyDesc {
	return RigidBodyDesc{
		BodyType:     BodyTypeKinematicPositionBased,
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

// SensorBall returns a ColliderDesc for a circular sensor trigger zone with
// collision events enabled.
func SensorBall(radius float32) ColliderDesc {
	return ColliderDesc{
		Shape:                 ShapeBall{Radius: radius},
		IsSensor:              true,
		EnableCollisionEvents: true,
	}
}

// SensorBox returns a ColliderDesc for a rectangular sensor trigger zone with
// the given half extents and collision events enabled.
func SensorBox(halfW, halfH float32) ColliderDesc {
	return ColliderDesc{
		Shape: ShapeCuboid{
			HalfWidth:  halfW,
			HalfHeight: halfH,
		},
		IsSensor:              true,
		EnableCollisionEvents: true,
	}
}

// ConvexPolygonCollider returns a ColliderDesc for a convex polygon built from
// the convex hull of points, with unit density and default friction (0.5).
func ConvexPolygonCollider(points []Vec2) ColliderDesc {
	return ColliderDesc{
		Shape:    ShapeConvexPolygon{Points: points},
		Density:  1,
		Friction: 0.5,
	}
}

// PolylineCollider returns a ColliderDesc for an open or closed polyline
// collider with unit density and default friction (0.5).
func PolylineCollider(vertices []Vec2, closed bool) ColliderDesc {
	return ColliderDesc{
		Shape:    ShapePolyline{Vertices: vertices, Closed: closed},
		Density:  1,
		Friction: 0.5,
	}
}

// SegmentCollider returns a ColliderDesc for a line segment collider from a to
// b, with unit density and default friction (0.5).
func SegmentCollider(a, b Vec2) ColliderDesc {
	return ColliderDesc{
		Shape:    ShapeSegment{A: a, B: b},
		Density:  1,
		Friction: 0.5,
	}
}
