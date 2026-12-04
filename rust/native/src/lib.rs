#[scarf::bridge]
#[allow(clippy::needless_pass_by_value)]
pub mod rapier {
    use std::sync::mpsc::{self, Receiver};
    use std::sync::{Mutex, PoisonError};

    use rapier2d::dynamics::{
        CCDSolver, FixedJointBuilder, ImpulseJointHandle, ImpulseJointSet, IntegrationParameters,
        IslandManager, MultibodyJointSet, PrismaticJointBuilder, RevoluteJointBuilder, RigidBody,
        RigidBodyBuilder, RigidBodyHandle as RapierBodyHandle, RigidBodySet, RigidBodyType,
        SoftBodySet, SpringJointBuilder,
    };
    use rapier2d::geometry::{
        ColliderBuilder, ColliderHandle as RapierColliderHandle, ColliderSet,
        CollisionEvent as RapierCollisionEvent, ContactForceEvent as RapierContactForceEvent,
        DefaultBroadPhase, Group, InteractionGroups, InteractionTestMode, NarrowPhase, Ray,
        SharedShape,
    };
    use rapier2d::math::{Pose, Vector};
    use rapier2d::parry::query::ShapeCastOptions;
    use rapier2d::pipeline::{ActiveEvents, ChannelEventCollector, PhysicsPipeline, QueryFilter};

    #[scarf(pod)]
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct Vec2 {
        pub x: f32,
        pub y: f32,
    }

    #[scarf(pod)]
    #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
    pub struct BodyHandle {
        pub index: u32,
        pub generation: u32,
    }

    #[scarf(pod)]
    #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
    pub struct ColliderHandle {
        pub index: u32,
        pub generation: u32,
    }

    #[scarf(pod)]
    #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
    pub struct JointHandle {
        pub index: u32,
        pub generation: u32,
    }

    #[scarf(pod)]
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct BodyState {
        pub index: u32,
        pub generation: u32,
        pub x: f32,
        pub y: f32,
        pub angle: f32,
        pub vx: f32,
        pub vy: f32,
        pub angvel: f32,
    }

    #[scarf(pod)]
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct RayHit {
        pub body_index: u32,
        pub body_generation: u32,
        pub toi: f32,
        pub x: f32,
        pub y: f32,
        pub normal_x: f32,
        pub normal_y: f32,
    }

    #[scarf(pod)]
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct CollisionEvent {
        pub collider1_index: u32,
        pub collider1_generation: u32,
        pub collider2_index: u32,
        pub collider2_generation: u32,
        pub started: bool,
        pub is_sensor: bool,
        pub removed: bool,
    }

    #[scarf(pod)]
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct ContactForceEvent {
        pub collider1_index: u32,
        pub collider1_generation: u32,
        pub collider2_index: u32,
        pub collider2_generation: u32,
        pub total_force_x: f32,
        pub total_force_y: f32,
        pub total_force_magnitude: f32,
        pub max_force_magnitude: f32,
    }

    #[scarf(export)]
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum BodyType {
        Dynamic,
        Fixed,
        KinematicPositionBased,
        KinematicVelocityBased,
    }

    #[scarf(export)]
    #[derive(Clone, Debug, PartialEq)]
    pub enum Shape {
        Ball { radius: f32 },
        Cuboid { half_width: f32, half_height: f32 },
        CapsuleY { half_height: f32, radius: f32 },
        ConvexPolygon { points: Vec<Vec2> },
        Polyline { vertices: Vec<Vec2>, closed: bool },
        Segment { a: Vec2, b: Vec2 },
    }

    #[scarf(export)]
    #[derive(Clone, Debug, PartialEq, Eq)]
    pub enum RapierError {
        InvalidBody,
        InvalidCollider,
        InvalidJoint,
        InvalidShape(String),
        BufferTooSmall { need: usize, got: usize },
    }

    #[scarf(record)]
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct RigidBodyDesc {
        pub body_type: BodyType,
        pub position: Vec2,
        pub rotation: f32,
        pub linvel: Vec2,
        pub angvel: f32,
        pub linear_damping: f32,
        pub angular_damping: f32,
        pub gravity_scale: f32,
        pub ccd_enabled: bool,
    }

    #[scarf(record)]
    #[derive(Clone, Debug, PartialEq)]
    pub struct ColliderDesc {
        pub shape: Shape,
        pub density: f32,
        pub friction: f32,
        pub restitution: f32,
        pub is_sensor: bool,
        pub membership: u32,
        pub filter: u32,
        pub enable_collision_events: bool,
        pub enable_contact_force_events: bool,
    }

    struct WorldState {
        physics_pipeline: PhysicsPipeline,
        integration_parameters: IntegrationParameters,
        island_manager: IslandManager,
        broad_phase: DefaultBroadPhase,
        narrow_phase: NarrowPhase,
        bodies: RigidBodySet,
        colliders: ColliderSet,
        impulse_joints: ImpulseJointSet,
        multibody_joints: MultibodyJointSet,
        soft_bodies: SoftBodySet,
        ccd_solver: CCDSolver,
        event_collector: ChannelEventCollector,
        collision_recv: Receiver<RapierCollisionEvent>,
        contact_force_recv: Receiver<RapierContactForceEvent>,
        gravity: Vector,
    }

    impl WorldState {
        fn new(gravity: Vec2) -> Self {
            let (collision_send, collision_recv) = mpsc::channel();
            let (contact_force_send, contact_force_recv) = mpsc::channel();
            let (soft_body_tear_send, _soft_body_tear_recv) = mpsc::channel();
            let event_collector =
                ChannelEventCollector::new(collision_send, contact_force_send, soft_body_tear_send);

            Self {
                physics_pipeline: PhysicsPipeline::new(),
                integration_parameters: IntegrationParameters::default(),
                island_manager: IslandManager::new(),
                broad_phase: DefaultBroadPhase::new(),
                narrow_phase: NarrowPhase::new(),
                bodies: RigidBodySet::new(),
                colliders: ColliderSet::new(),
                impulse_joints: ImpulseJointSet::new(),
                multibody_joints: MultibodyJointSet::new(),
                soft_bodies: SoftBodySet::new(),
                ccd_solver: CCDSolver::new(),
                event_collector,
                collision_recv,
                contact_force_recv,
                gravity: Vector::new(gravity.x, gravity.y),
            }
        }

        fn step_once(&mut self) {
            self.physics_pipeline.step(
                self.gravity,
                &self.integration_parameters,
                &mut self.island_manager,
                &mut self.broad_phase,
                &mut self.narrow_phase,
                &mut self.bodies,
                &mut self.colliders,
                &mut self.impulse_joints,
                &mut self.multibody_joints,
                &mut self.soft_bodies,
                &mut self.ccd_solver,
                &(),
                &self.event_collector,
            );
        }
    }

    #[scarf(object)]
    pub struct World {
        state: Mutex<WorldState>,
    }

    fn body_handle_from_rapier(handle: RapierBodyHandle) -> BodyHandle {
        let (index, generation) = handle.into_raw_parts();
        BodyHandle { index, generation }
    }

    fn body_handle_to_rapier(handle: BodyHandle) -> RapierBodyHandle {
        RapierBodyHandle::from_raw_parts(handle.index, handle.generation)
    }

    fn collider_handle_from_rapier(handle: RapierColliderHandle) -> ColliderHandle {
        let (index, generation) = handle.into_raw_parts();
        ColliderHandle { index, generation }
    }

    fn joint_handle_from_rapier(handle: ImpulseJointHandle) -> JointHandle {
        let (index, generation) = handle.into_raw_parts();
        JointHandle { index, generation }
    }

    fn joint_handle_to_rapier(handle: JointHandle) -> ImpulseJointHandle {
        ImpulseJointHandle::from_raw_parts(handle.index, handle.generation)
    }

    fn body_to_state(handle: BodyHandle, rb: &RigidBody) -> BodyState {
        let pos = rb.translation();
        let vel = rb.linvel();
        BodyState {
            index: handle.index,
            generation: handle.generation,
            x: pos.x,
            y: pos.y,
            angle: rb.rotation().angle(),
            vx: vel.x,
            vy: vel.y,
            angvel: rb.angvel(),
        }
    }

    fn build_shared_shape(shape: Shape) -> Result<SharedShape, RapierError> {
        match shape {
            Shape::Ball { radius } => {
                if !radius.is_finite() || radius <= 0.0 {
                    return Err(RapierError::InvalidShape(
                        "ball radius must be finite and positive".to_string(),
                    ));
                }
                Ok(SharedShape::ball(radius))
            }
            Shape::Cuboid {
                half_width,
                half_height,
            } => {
                if !half_width.is_finite()
                    || half_width <= 0.0
                    || !half_height.is_finite()
                    || half_height <= 0.0
                {
                    return Err(RapierError::InvalidShape(
                        "cuboid half extents must be finite and positive".to_string(),
                    ));
                }
                Ok(SharedShape::cuboid(half_width, half_height))
            }
            Shape::CapsuleY {
                half_height,
                radius,
            } => {
                if !half_height.is_finite()
                    || half_height < 0.0
                    || !radius.is_finite()
                    || radius <= 0.0
                {
                    return Err(RapierError::InvalidShape(
                        "capsule half_height must be finite and non-negative, radius must be finite and positive".to_string(),
                    ));
                }
                Ok(SharedShape::capsule_y(half_height, radius))
            }
            Shape::ConvexPolygon { points } => {
                if points.len() < 3 {
                    return Err(RapierError::InvalidShape(
                        "convex polygon requires at least 3 points".to_string(),
                    ));
                }
                let mut vecs = Vec::with_capacity(points.len());
                for p in points {
                    if !p.x.is_finite() || !p.y.is_finite() {
                        return Err(RapierError::InvalidShape(
                            "convex polygon points must be finite".to_string(),
                        ));
                    }
                    vecs.push(Vector::new(p.x, p.y));
                }
                SharedShape::convex_hull(&vecs).ok_or_else(|| {
                    RapierError::InvalidShape(
                        "points do not form a valid convex polygon".to_string(),
                    )
                })
            }
            Shape::Polyline { vertices, closed } => {
                let min_verts = if closed { 3 } else { 2 };
                if vertices.len() < min_verts {
                    return Err(RapierError::InvalidShape(format!(
                        "polyline requires at least {min_verts} vertices"
                    )));
                }
                let Ok(count) = u32::try_from(vertices.len()) else {
                    return Err(RapierError::InvalidShape(
                        "polyline has too many vertices".to_string(),
                    ));
                };
                let mut vecs = Vec::with_capacity(vertices.len());
                for v in vertices {
                    if !v.x.is_finite() || !v.y.is_finite() {
                        return Err(RapierError::InvalidShape(
                            "polyline vertices must be finite".to_string(),
                        ));
                    }
                    vecs.push(Vector::new(v.x, v.y));
                }
                let indices = if closed {
                    let mut idx = Vec::with_capacity(vecs.len());
                    for i in 1..count {
                        idx.push([i - 1, i]);
                    }
                    idx.push([count - 1, 0]);
                    Some(idx)
                } else {
                    None
                };
                Ok(SharedShape::polyline(vecs, indices))
            }
            Shape::Segment { a, b } => {
                if !a.x.is_finite() || !a.y.is_finite() || !b.x.is_finite() || !b.y.is_finite() {
                    return Err(RapierError::InvalidShape(
                        "segment endpoints must be finite".to_string(),
                    ));
                }
                Ok(SharedShape::segment(
                    Vector::new(a.x, a.y),
                    Vector::new(b.x, b.y),
                ))
            }
        }
    }

    fn build_collider(desc: ColliderDesc) -> Result<ColliderBuilder, RapierError> {
        let shape = build_shared_shape(desc.shape)?;

        let membership = if desc.membership == 0 {
            Group::ALL
        } else {
            Group::from_bits_truncate(desc.membership)
        };
        let filter = if desc.filter == 0 {
            Group::ALL
        } else {
            Group::from_bits_truncate(desc.filter)
        };
        let groups = InteractionGroups::new(membership, filter, InteractionTestMode::And);

        let mut active_events = ActiveEvents::empty();
        if desc.enable_collision_events || desc.is_sensor {
            active_events |= ActiveEvents::COLLISION_EVENTS;
        }
        if desc.enable_contact_force_events {
            active_events |= ActiveEvents::CONTACT_FORCE_EVENTS;
        }

        Ok(ColliderBuilder::new(shape)
            .density(desc.density)
            .friction(desc.friction)
            .restitution(desc.restitution)
            .sensor(desc.is_sensor)
            .collision_groups(groups)
            .active_events(active_events))
    }

    impl World {
        #[scarf(export)]
        pub fn new(gravity: Vec2) -> Self {
            Self {
                state: Mutex::new(WorldState::new(gravity)),
            }
        }

        #[scarf(export)]
        pub fn set_gravity(&self, gravity: Vec2) {
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            state.gravity = Vector::new(gravity.x, gravity.y);
        }

        #[scarf(export)]
        pub fn set_dt(&self, dt: f32) {
            if dt.is_finite() && dt > 0.0 {
                let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
                state.integration_parameters.dt = dt;
            }
        }

        #[scarf(export)]
        pub fn add_body(&self, desc: RigidBodyDesc) -> BodyHandle {
            let rb_type = match desc.body_type {
                BodyType::Dynamic => RigidBodyType::Dynamic,
                BodyType::Fixed => RigidBodyType::Fixed,
                BodyType::KinematicPositionBased => RigidBodyType::KinematicPositionBased,
                BodyType::KinematicVelocityBased => RigidBodyType::KinematicVelocityBased,
            };
            let rb = RigidBodyBuilder::new(rb_type)
                .translation(Vector::new(desc.position.x, desc.position.y))
                .rotation(desc.rotation)
                .linvel(Vector::new(desc.linvel.x, desc.linvel.y))
                .angvel(desc.angvel)
                .linear_damping(desc.linear_damping)
                .angular_damping(desc.angular_damping)
                .gravity_scale(desc.gravity_scale)
                .ccd_enabled(desc.ccd_enabled)
                .build();
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            body_handle_from_rapier(state.bodies.insert(rb))
        }

        #[scarf(export)]
        pub fn remove_body(&self, handle: BodyHandle) -> Result<(), RapierError> {
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            let WorldState {
                island_manager,
                bodies,
                colliders,
                impulse_joints,
                multibody_joints,
                soft_bodies,
                ..
            } = &mut *state;
            let removed = bodies.remove(
                body_handle_to_rapier(handle),
                island_manager,
                colliders,
                impulse_joints,
                multibody_joints,
                soft_bodies,
                true,
            );
            if removed.is_none() {
                return Err(RapierError::InvalidBody);
            }
            Ok(())
        }

        #[scarf(export)]
        pub fn add_collider(
            &self,
            parent: BodyHandle,
            desc: ColliderDesc,
        ) -> Result<ColliderHandle, RapierError> {
            let collider = build_collider(desc)?.build();
            let parent_handle = body_handle_to_rapier(parent);
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            if !state.bodies.contains(parent_handle) {
                return Err(RapierError::InvalidBody);
            }
            let WorldState {
                integration_parameters,
                broad_phase,
                bodies,
                colliders,
                ..
            } = &mut *state;
            let handle = colliders.insert_with_parent(collider, parent_handle, bodies);
            if let Some(co) = colliders.get(handle) {
                let aabb = co.compute_aabb();
                broad_phase.set_aabb(integration_parameters, handle, aabb);
            }
            Ok(collider_handle_from_rapier(handle))
        }

        #[scarf(export)]
        pub fn step(&self) {
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            state.step_once();
        }

        #[scarf(export)]
        pub fn step_n(&self, steps: u32) {
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            for _ in 0..steps {
                state.step_once();
            }
        }

        #[scarf(export)]
        pub fn drain_collision_events(&self) -> Vec<CollisionEvent> {
            let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            let mut events = Vec::new();
            while let Ok(ev) = state.collision_recv.try_recv() {
                let (collider1_index, collider1_generation) = ev.collider1().into_raw_parts();
                let (collider2_index, collider2_generation) = ev.collider2().into_raw_parts();
                events.push(CollisionEvent {
                    collider1_index,
                    collider1_generation,
                    collider2_index,
                    collider2_generation,
                    started: ev.started(),
                    is_sensor: ev.sensor(),
                    removed: ev.removed(),
                });
            }
            events
        }

        #[scarf(export)]
        pub fn drain_contact_force_events(&self) -> Vec<ContactForceEvent> {
            let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            let mut events = Vec::new();
            while let Ok(ev) = state.contact_force_recv.try_recv() {
                let (collider1_index, collider1_generation) = ev.collider1.into_raw_parts();
                let (collider2_index, collider2_generation) = ev.collider2.into_raw_parts();
                events.push(ContactForceEvent {
                    collider1_index,
                    collider1_generation,
                    collider2_index,
                    collider2_generation,
                    total_force_x: ev.total_force.x,
                    total_force_y: ev.total_force.y,
                    total_force_magnitude: ev.total_force_magnitude,
                    max_force_magnitude: ev.max_force_magnitude,
                });
            }
            events
        }

        #[scarf(export)]
        pub fn add_revolute_joint(
            &self,
            body1: BodyHandle,
            body2: BodyHandle,
            anchor1: Vec2,
            anchor2: Vec2,
        ) -> Result<JointHandle, RapierError> {
            let b1 = body_handle_to_rapier(body1);
            let b2 = body_handle_to_rapier(body2);
            let joint = RevoluteJointBuilder::new()
                .local_anchor1(Vector::new(anchor1.x, anchor1.y))
                .local_anchor2(Vector::new(anchor2.x, anchor2.y))
                .build();
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            if !state.bodies.contains(b1) || !state.bodies.contains(b2) {
                return Err(RapierError::InvalidBody);
            }
            let handle = state.impulse_joints.insert(b1, b2, joint, true);
            Ok(joint_handle_from_rapier(handle))
        }

        #[scarf(export)]
        pub fn add_fixed_joint(
            &self,
            body1: BodyHandle,
            body2: BodyHandle,
            anchor1: Vec2,
            anchor2: Vec2,
        ) -> Result<JointHandle, RapierError> {
            let b1 = body_handle_to_rapier(body1);
            let b2 = body_handle_to_rapier(body2);
            let joint = FixedJointBuilder::new()
                .local_anchor1(Vector::new(anchor1.x, anchor1.y))
                .local_anchor2(Vector::new(anchor2.x, anchor2.y))
                .build();
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            if !state.bodies.contains(b1) || !state.bodies.contains(b2) {
                return Err(RapierError::InvalidBody);
            }
            let handle = state.impulse_joints.insert(b1, b2, joint, true);
            Ok(joint_handle_from_rapier(handle))
        }

        #[scarf(export)]
        #[allow(clippy::too_many_arguments)]
        pub fn add_prismatic_joint(
            &self,
            body1: BodyHandle,
            body2: BodyHandle,
            axis: Vec2,
            anchor1: Vec2,
            anchor2: Vec2,
            min_limit: f32,
            max_limit: f32,
        ) -> Result<JointHandle, RapierError> {
            let b1 = body_handle_to_rapier(body1);
            let b2 = body_handle_to_rapier(body2);
            let axis_vec = Vector::new(axis.x, axis.y)
                .try_normalize()
                .ok_or(RapierError::InvalidJoint)?;
            let mut builder = PrismaticJointBuilder::new(axis_vec)
                .local_anchor1(Vector::new(anchor1.x, anchor1.y))
                .local_anchor2(Vector::new(anchor2.x, anchor2.y));
            if !min_limit.is_nan()
                && !max_limit.is_nan()
                && min_limit <= max_limit
                && (min_limit.is_finite() || max_limit.is_finite())
            {
                builder = builder.limits([min_limit, max_limit]);
            }
            let joint = builder.build();
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            if !state.bodies.contains(b1) || !state.bodies.contains(b2) {
                return Err(RapierError::InvalidBody);
            }
            let handle = state.impulse_joints.insert(b1, b2, joint, true);
            Ok(joint_handle_from_rapier(handle))
        }

        #[scarf(export)]
        #[allow(clippy::too_many_arguments)]
        pub fn add_spring_joint(
            &self,
            body1: BodyHandle,
            body2: BodyHandle,
            rest_length: f32,
            stiffness: f32,
            damping: f32,
            anchor1: Vec2,
            anchor2: Vec2,
        ) -> Result<JointHandle, RapierError> {
            if !rest_length.is_finite()
                || rest_length < 0.0
                || !stiffness.is_finite()
                || stiffness < 0.0
                || !damping.is_finite()
                || damping < 0.0
            {
                return Err(RapierError::InvalidJoint);
            }
            let b1 = body_handle_to_rapier(body1);
            let b2 = body_handle_to_rapier(body2);
            let joint = SpringJointBuilder::new(rest_length, stiffness, damping)
                .local_anchor1(Vector::new(anchor1.x, anchor1.y))
                .local_anchor2(Vector::new(anchor2.x, anchor2.y))
                .build();
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            if !state.bodies.contains(b1) || !state.bodies.contains(b2) {
                return Err(RapierError::InvalidBody);
            }
            let handle = state.impulse_joints.insert(b1, b2, joint, true);
            Ok(joint_handle_from_rapier(handle))
        }

        #[scarf(export)]
        pub fn remove_joint(&self, handle: JointHandle, wake_up: bool) -> Result<(), RapierError> {
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            let removed = state
                .impulse_joints
                .remove(joint_handle_to_rapier(handle), wake_up);
            if removed.is_none() {
                return Err(RapierError::InvalidJoint);
            }
            Ok(())
        }

        #[scarf(export)]
        pub fn body_state(&self, handle: BodyHandle) -> Result<BodyState, RapierError> {
            let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            let rb = state
                .bodies
                .get(body_handle_to_rapier(handle))
                .ok_or(RapierError::InvalidBody)?;
            Ok(body_to_state(handle, rb))
        }

        #[scarf(export)]
        pub fn body_states_into(
            &self,
            handles: &[BodyHandle],
            out: &mut [BodyState],
        ) -> Result<usize, RapierError> {
            if out.len() < handles.len() {
                return Err(RapierError::BufferTooSmall {
                    need: handles.len(),
                    got: out.len(),
                });
            }
            let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            for (handle, slot) in handles.iter().zip(out.iter_mut()) {
                let rb = state
                    .bodies
                    .get(body_handle_to_rapier(*handle))
                    .ok_or(RapierError::InvalidBody)?;
                *slot = body_to_state(*handle, rb);
            }
            Ok(handles.len())
        }

        #[scarf(export)]
        pub fn set_position(
            &self,
            handle: BodyHandle,
            pos: Vec2,
            rotation: f32,
        ) -> Result<(), RapierError> {
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            let rb = state
                .bodies
                .get_mut(body_handle_to_rapier(handle))
                .ok_or(RapierError::InvalidBody)?;
            rb.set_position(Pose::new(Vector::new(pos.x, pos.y), rotation), true);
            let body_pos = *rb.position();
            let attached: Vec<RapierColliderHandle> = rb.colliders().to_vec();
            let WorldState {
                integration_parameters,
                broad_phase,
                colliders,
                ..
            } = &mut *state;
            for ch in attached {
                if let Some(co) = colliders.get_mut(ch) {
                    if let Some(wrt) = co.position_wrt_parent() {
                        let new_pos = body_pos * *wrt;
                        co.set_position(new_pos);
                    }
                    let aabb = co.compute_aabb();
                    broad_phase.set_aabb(integration_parameters, ch, aabb);
                }
            }
            Ok(())
        }

        #[scarf(export)]
        pub fn set_linvel(&self, handle: BodyHandle, vel: Vec2) -> Result<(), RapierError> {
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            let rb = state
                .bodies
                .get_mut(body_handle_to_rapier(handle))
                .ok_or(RapierError::InvalidBody)?;
            rb.set_linvel(Vector::new(vel.x, vel.y), true);
            Ok(())
        }

        #[scarf(export)]
        pub fn set_ccd_enabled(
            &self,
            handle: BodyHandle,
            enabled: bool,
        ) -> Result<(), RapierError> {
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            let rb = state
                .bodies
                .get_mut(body_handle_to_rapier(handle))
                .ok_or(RapierError::InvalidBody)?;
            rb.enable_ccd(enabled);
            Ok(())
        }

        #[scarf(export)]
        pub fn apply_impulse(&self, handle: BodyHandle, impulse: Vec2) -> Result<(), RapierError> {
            let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            let rb = state
                .bodies
                .get_mut(body_handle_to_rapier(handle))
                .ok_or(RapierError::InvalidBody)?;
            rb.apply_impulse(Vector::new(impulse.x, impulse.y), true);
            Ok(())
        }

        #[scarf(export)]
        pub fn cast_ray(
            &self,
            origin: Vec2,
            dir: Vec2,
            max_toi: f32,
            solid: bool,
        ) -> Option<RayHit> {
            if !origin.x.is_finite()
                || !origin.y.is_finite()
                || !dir.x.is_finite()
                || !dir.y.is_finite()
                || (dir.x == 0.0 && dir.y == 0.0)
                || max_toi < 0.0
                || max_toi.is_nan()
            {
                return None;
            }
            let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            let qp = state.broad_phase.as_query_pipeline(
                state.narrow_phase.query_dispatcher(),
                &state.bodies,
                &state.colliders,
                QueryFilter::default(),
            );
            let ray = Ray::new(Vector::new(origin.x, origin.y), Vector::new(dir.x, dir.y));
            let (collider_handle, hit) = qp.cast_ray_and_get_normal(&ray, max_toi, solid)?;
            let (body_index, body_generation) = state
                .colliders
                .get(collider_handle)
                .and_then(|co| co.parent())
                .map(RapierBodyHandle::into_raw_parts)
                .unwrap_or((u32::MAX, u32::MAX));
            let hit_point = ray.origin + ray.dir * hit.time_of_impact;
            Some(RayHit {
                body_index,
                body_generation,
                toi: hit.time_of_impact,
                x: hit_point.x,
                y: hit_point.y,
                normal_x: hit.normal.x,
                normal_y: hit.normal.y,
            })
        }

        #[scarf(export)]
        pub fn intersections_with_point(&self, point: Vec2) -> Vec<ColliderHandle> {
            if !point.x.is_finite() || !point.y.is_finite() {
                return Vec::new();
            }
            let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            let qp = state.broad_phase.as_query_pipeline(
                state.narrow_phase.query_dispatcher(),
                &state.bodies,
                &state.colliders,
                QueryFilter::default(),
            );
            qp.intersect_point(Vector::new(point.x, point.y))
                .map(|(ch, _)| collider_handle_from_rapier(ch))
                .collect()
        }

        #[scarf(export)]
        pub fn cast_shape(
            &self,
            shape: Shape,
            origin: Vec2,
            rotation: f32,
            vel: Vec2,
            max_toi: f32,
        ) -> Option<RayHit> {
            if !origin.x.is_finite()
                || !origin.y.is_finite()
                || !rotation.is_finite()
                || !vel.x.is_finite()
                || !vel.y.is_finite()
                || (vel.x == 0.0 && vel.y == 0.0)
                || max_toi < 0.0
                || max_toi.is_nan()
            {
                return None;
            }
            let shared_shape = build_shared_shape(shape).ok()?;
            let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            let qp = state.broad_phase.as_query_pipeline(
                state.narrow_phase.query_dispatcher(),
                &state.bodies,
                &state.colliders,
                QueryFilter::default(),
            );
            let shape_pos = Pose::new(Vector::new(origin.x, origin.y), rotation);
            let shape_vel = Vector::new(vel.x, vel.y);
            let options = ShapeCastOptions::with_max_time_of_impact(max_toi);
            let (collider_handle, hit) =
                qp.cast_shape(&shape_pos, shape_vel, shared_shape.as_ref(), options)?;
            let (body_index, body_generation) = state
                .colliders
                .get(collider_handle)
                .and_then(|co| co.parent())
                .map(RapierBodyHandle::into_raw_parts)
                .unwrap_or((u32::MAX, u32::MAX));
            Some(RayHit {
                body_index,
                body_generation,
                toi: hit.time_of_impact,
                x: hit.witness1.x,
                y: hit.witness1.y,
                normal_x: hit.normal1.x,
                normal_y: hit.normal1.y,
            })
        }

        #[scarf(export)]
        pub fn body_count(&self) -> usize {
            let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            state.bodies.len()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::rapier::{
        BodyHandle, BodyState, BodyType, ColliderDesc, JointHandle, RapierError, RigidBodyDesc,
        Shape, Vec2, World,
    };

    fn dynamic_body(x: f32, y: f32) -> RigidBodyDesc {
        RigidBodyDesc {
            body_type: BodyType::Dynamic,
            position: Vec2 { x, y },
            rotation: 0.0,
            linvel: Vec2 { x: 0.0, y: 0.0 },
            angvel: 0.0,
            linear_damping: 0.0,
            angular_damping: 0.0,
            gravity_scale: 1.0,
            ccd_enabled: false,
        }
    }

    fn fixed_body(x: f32, y: f32) -> RigidBodyDesc {
        RigidBodyDesc {
            body_type: BodyType::Fixed,
            ..dynamic_body(x, y)
        }
    }

    fn collider(shape: Shape, restitution: f32) -> ColliderDesc {
        ColliderDesc {
            shape,
            density: 1.0,
            friction: 0.5,
            restitution,
            is_sensor: false,
            membership: 0,
            filter: 0,
            enable_collision_events: false,
            enable_contact_force_events: false,
        }
    }

    fn ball_collider(radius: f32, restitution: f32) -> ColliderDesc {
        collider(Shape::Ball { radius }, restitution)
    }

    fn box_collider(half_width: f32, half_height: f32, restitution: f32) -> ColliderDesc {
        collider(
            Shape::Cuboid {
                half_width,
                half_height,
            },
            restitution,
        )
    }

    #[test]
    fn ball_falls_and_rests_on_floor() {
        let world = World::new(Vec2 { x: 0.0, y: -9.81 });
        let floor = world.add_body(fixed_body(0.0, -0.5));
        world
            .add_collider(floor, box_collider(10.0, 0.5, 0.0))
            .unwrap();

        let ball = world.add_body(dynamic_body(0.0, 5.0));
        world.add_collider(ball, ball_collider(0.5, 0.0)).unwrap();

        assert_eq!(world.body_count(), 2);
        world.step_n(240);

        let st = world.body_state(ball).unwrap();
        assert!(
            (st.y - 0.5).abs() < 0.05,
            "expected ball resting at y ~= 0.5, got {}",
            st.y
        );
        assert!(st.vy.abs() < 0.1, "expected settled vy ~= 0, got {}", st.vy);
    }

    #[test]
    fn restitution_causes_bounce() {
        let world = World::new(Vec2 { x: 0.0, y: -9.81 });
        let floor = world.add_body(fixed_body(0.0, -0.5));
        world
            .add_collider(floor, box_collider(10.0, 0.5, 0.9))
            .unwrap();

        let ball = world.add_body(dynamic_body(0.0, 3.0));
        world.add_collider(ball, ball_collider(0.5, 0.9)).unwrap();

        let mut bounced_up = false;
        for _ in 0..120 {
            world.step();
            let st = world.body_state(ball).unwrap();
            if st.vy > 1.0 {
                bounced_up = true;
                break;
            }
        }
        assert!(
            bounced_up,
            "expected ball with restitution=0.9 to bounce upward"
        );
    }

    #[test]
    fn impulse_and_raycast_and_batch_states() {
        let world = World::new(Vec2 { x: 0.0, y: 0.0 });
        let box_body = world.add_body(fixed_body(5.0, 0.0));
        world
            .add_collider(box_body, box_collider(1.0, 1.0, 0.0))
            .unwrap();

        // Immediate raycast before any step hits left face at x = 4.0.
        let hit = world
            .cast_ray(Vec2 { x: 0.0, y: 0.0 }, Vec2 { x: 1.0, y: 0.0 }, 20.0, true)
            .expect("expected ray hit");
        assert_eq!(hit.body_index, box_body.index);
        assert_eq!(hit.body_generation, box_body.generation);
        assert!((hit.toi - 4.0).abs() < 1e-4, "toi = {}", hit.toi);
        assert!((hit.x - 4.0).abs() < 1e-4, "x = {}", hit.x);
        assert!(
            (hit.normal_x + 1.0).abs() < 1e-4,
            "normal_x = {}",
            hit.normal_x
        );

        // Move box and verify raycast updates immediately.
        world
            .set_position(box_body, Vec2 { x: 8.0, y: 0.0 }, 0.0)
            .unwrap();
        let moved_hit = world
            .cast_ray(Vec2 { x: 0.0, y: 0.0 }, Vec2 { x: 1.0, y: 0.0 }, 20.0, true)
            .expect("expected ray hit after move");
        assert!(
            (moved_hit.toi - 7.0).abs() < 1e-4,
            "toi = {}",
            moved_hit.toi
        );

        // Impulse + batch read.
        let mover = world.add_body(dynamic_body(0.0, 0.0));
        world.add_collider(mover, ball_collider(0.5, 0.0)).unwrap();
        world.set_ccd_enabled(mover, true).unwrap();
        world
            .apply_impulse(mover, Vec2 { x: 10.0, y: 0.0 })
            .unwrap();
        world.step_n(10);

        let handles = [box_body, mover];
        let mut small = [BodyState {
            index: 0,
            generation: 0,
            x: 0.0,
            y: 0.0,
            angle: 0.0,
            vx: 0.0,
            vy: 0.0,
            angvel: 0.0,
        }; 1];
        assert_eq!(
            world.body_states_into(&handles, &mut small),
            Err(RapierError::BufferTooSmall { need: 2, got: 1 })
        );

        let mut out = [small[0]; 2];
        let n = world.body_states_into(&handles, &mut out).unwrap();
        assert_eq!(n, 2);
        assert!(
            out[1].x > 0.5,
            "mover should have moved right: x={}",
            out[1].x
        );
        assert!(
            out[1].vx > 0.0,
            "mover vx should be positive: vx={}",
            out[1].vx
        );

        // Remove body and verify InvalidBody error.
        world.remove_body(mover).unwrap();
        assert_eq!(world.body_count(), 1);
        assert_eq!(world.body_state(mover), Err(RapierError::InvalidBody));
        assert_eq!(world.remove_body(mover), Err(RapierError::InvalidBody));
        assert_eq!(
            world.body_state(BodyHandle {
                index: 999,
                generation: 999
            }),
            Err(RapierError::InvalidBody)
        );
    }

    #[test]
    fn collision_sensor_and_contact_force_events() {
        let world = World::new(Vec2 { x: 0.0, y: -9.81 });
        let floor = world.add_body(fixed_body(0.0, -0.5));
        let mut floor_col = box_collider(10.0, 0.5, 0.0);
        floor_col.enable_collision_events = true;
        floor_col.enable_contact_force_events = true;
        let floor_ch = world.add_collider(floor, floor_col).unwrap();

        // Sensor zone hovering above the floor.
        let sensor_body = world.add_body(fixed_body(0.0, 2.0));
        let mut sensor_col = box_collider(2.0, 0.5, 0.0);
        sensor_col.is_sensor = true;
        let sensor_ch = world.add_collider(sensor_body, sensor_col).unwrap();

        let ball = world.add_body(dynamic_body(0.0, 4.0));
        let mut ball_col = ball_collider(0.5, 0.0);
        ball_col.enable_collision_events = true;
        ball_col.enable_contact_force_events = true;
        let ball_ch = world.add_collider(ball, ball_col).unwrap();

        world.step_n(180);

        let collisions = world.drain_collision_events();
        assert!(
            collisions.iter().any(|ev| {
                ev.started
                    && ev.is_sensor
                    && ((ev.collider1_index == sensor_ch.index
                        && ev.collider2_index == ball_ch.index)
                        || (ev.collider1_index == ball_ch.index
                            && ev.collider2_index == sensor_ch.index))
            }),
            "expected sensor collision start event, got {collisions:?}"
        );
        assert!(
            collisions.iter().any(|ev| {
                ev.started
                    && !ev.is_sensor
                    && ((ev.collider1_index == floor_ch.index
                        && ev.collider2_index == ball_ch.index)
                        || (ev.collider1_index == ball_ch.index
                            && ev.collider2_index == floor_ch.index))
            }),
            "expected solid collision start event, got {collisions:?}"
        );
        assert!(world.drain_collision_events().is_empty());

        let forces = world.drain_contact_force_events();
        assert!(
            forces.iter().any(|ev| ev.total_force_magnitude > 0.0),
            "expected positive contact force event, got {forces:?}"
        );
        assert!(world.drain_contact_force_events().is_empty());
    }

    #[test]
    fn joints_constrain_bodies() {
        let world = World::new(Vec2 { x: 0.0, y: -9.81 });
        let anchor = world.add_body(fixed_body(0.0, 5.0));
        let bob = world.add_body(dynamic_body(2.0, 5.0));
        world.add_collider(bob, ball_collider(0.5, 0.0)).unwrap();

        let rev = world
            .add_revolute_joint(
                anchor,
                bob,
                Vec2 { x: 0.0, y: 0.0 },
                Vec2 { x: -2.0, y: 0.0 },
            )
            .unwrap();
        world.step_n(60);
        let st = world.body_state(bob).unwrap();
        let dist = (st.x * st.x + (st.y - 5.0) * (st.y - 5.0)).sqrt();
        assert!(
            (dist - 2.0).abs() < 0.15,
            "revolute joint should maintain ~2.0 radius, got {dist}"
        );

        world.remove_joint(rev, true).unwrap();
        assert_eq!(
            world.remove_joint(rev, true),
            Err(RapierError::InvalidJoint)
        );
        assert_eq!(
            world.remove_joint(
                JointHandle {
                    index: 99,
                    generation: 99
                },
                true
            ),
            Err(RapierError::InvalidJoint)
        );

        let fixed_other = world.add_body(dynamic_body(0.0, 3.0));
        world
            .add_collider(fixed_other, ball_collider(0.4, 0.0))
            .unwrap();
        let _fj = world
            .add_fixed_joint(
                anchor,
                fixed_other,
                Vec2 { x: 0.0, y: -2.0 },
                Vec2 { x: 0.0, y: 0.0 },
            )
            .unwrap();

        let slider = world.add_body(dynamic_body(0.0, 5.0));
        world.add_collider(slider, ball_collider(0.3, 0.0)).unwrap();
        let _pj = world
            .add_prismatic_joint(
                anchor,
                slider,
                Vec2 { x: 0.0, y: 1.0 },
                Vec2 { x: 0.0, y: 0.0 },
                Vec2 { x: 0.0, y: 0.0 },
                -1.0,
                1.0,
            )
            .unwrap();

        let spring_bob = world.add_body(dynamic_body(3.0, 5.0));
        world
            .add_collider(spring_bob, ball_collider(0.5, 0.0))
            .unwrap();
        let _sj = world
            .add_spring_joint(
                anchor,
                spring_bob,
                2.0,
                50.0,
                5.0,
                Vec2 { x: 3.0, y: 0.0 },
                Vec2 { x: 0.0, y: 0.0 },
            )
            .unwrap();

        world.step_n(90);
        let fixed_st = world.body_state(fixed_other).unwrap();
        assert!(
            (fixed_st.y - 3.0).abs() < 0.1,
            "fixed joint should keep body near y=3.0, got {}",
            fixed_st.y
        );
        let slider_st = world.body_state(slider).unwrap();
        assert!(
            slider_st.y >= 3.85 && slider_st.y <= 6.15,
            "prismatic joint should clamp y within [4, 6], got {}",
            slider_st.y
        );
        let spring_st = world.body_state(spring_bob).unwrap();
        assert!(
            spring_st.y > 1.0,
            "spring joint should suspend body above free-fall, got y={}",
            spring_st.y
        );
    }

    #[test]
    fn collision_groups_and_complex_shapes_and_spatial_queries() {
        let world = World::new(Vec2 { x: 0.0, y: -9.81 });

        // Floor on layer 2 (bit 1).
        let floor = world.add_body(fixed_body(0.0, 0.0));
        let mut floor_desc = box_collider(10.0, 0.5, 0.0);
        floor_desc.membership = 1 << 1;
        floor_desc.filter = 1 << 1;
        let floor_ch = world.add_collider(floor, floor_desc).unwrap();

        // Ball on layer 1 (bit 0) should pass right through layer 2 floor.
        let ghost = world.add_body(dynamic_body(0.0, 2.0));
        let mut ghost_desc = ball_collider(0.5, 0.0);
        ghost_desc.membership = 1 << 0;
        ghost_desc.filter = 1 << 0;
        world.add_collider(ghost, ghost_desc).unwrap();

        // Convex polygon on layer 2 should rest on layer 2 floor.
        let poly_body = world.add_body(dynamic_body(3.0, 3.0));
        let mut poly_desc = collider(
            Shape::ConvexPolygon {
                points: vec![
                    Vec2 { x: -0.5, y: -0.5 },
                    Vec2 { x: 0.5, y: -0.5 },
                    Vec2 { x: 0.0, y: 0.5 },
                ],
            },
            0.0,
        );
        poly_desc.membership = 1 << 1;
        poly_desc.filter = 1 << 1;
        world.add_collider(poly_body, poly_desc).unwrap();

        // Segment and polyline shapes build cleanly.
        let wall = world.add_body(fixed_body(-6.0, 0.0));
        world
            .add_collider(
                wall,
                collider(
                    Shape::Segment {
                        a: Vec2 { x: 0.0, y: -2.0 },
                        b: Vec2 { x: 0.0, y: 2.0 },
                    },
                    0.0,
                ),
            )
            .unwrap();
        let ring = world.add_body(fixed_body(8.0, 5.0));
        world
            .add_collider(
                ring,
                collider(
                    Shape::Polyline {
                        vertices: vec![
                            Vec2 { x: -1.0, y: -1.0 },
                            Vec2 { x: 1.0, y: -1.0 },
                            Vec2 { x: 0.0, y: 1.0 },
                        ],
                        closed: true,
                    },
                    0.0,
                ),
            )
            .unwrap();

        // Point intersection query hits the floor at origin.
        let hits = world.intersections_with_point(Vec2 { x: 0.0, y: 0.0 });
        assert!(
            hits.contains(&floor_ch),
            "expected floor collider in point intersections, got {hits:?}"
        );

        // Shape cast downward hits the floor top at y = 0.5 (ball radius 0.5 ->
        // toi = 4.0).
        let cast = world
            .cast_shape(
                Shape::Ball { radius: 0.5 },
                Vec2 { x: -3.0, y: 5.0 },
                0.0,
                Vec2 { x: 0.0, y: -1.0 },
                10.0,
            )
            .expect("expected cast_shape hit");
        assert_eq!(cast.body_index, floor.index);
        assert!((cast.toi - 4.0).abs() < 1e-3, "toi = {}", cast.toi);
        assert!(
            (cast.normal_y - 1.0).abs() < 1e-3,
            "normal_y = {}",
            cast.normal_y
        );

        world.step_n(120);
        let ghost_st = world.body_state(ghost).unwrap();
        assert!(
            ghost_st.y < -2.0,
            "layer 1 ball should fall through layer 2 floor, got y={}",
            ghost_st.y
        );
        let poly_st = world.body_state(poly_body).unwrap();
        assert!(
            poly_st.y > 0.4 && poly_st.y < 1.5,
            "layer 2 polygon should rest on layer 2 floor, got y={}",
            poly_st.y
        );
    }

    #[test]
    fn invalid_shape_returns_error() {
        let world = World::new(Vec2 { x: 0.0, y: -9.81 });
        let body = world.add_body(dynamic_body(0.0, 0.0));
        assert!(matches!(
            world.add_collider(body, ball_collider(0.0, 0.0)),
            Err(RapierError::InvalidShape(_))
        ));
        assert!(matches!(
            world.add_collider(body, box_collider(-1.0, 1.0, 0.0)),
            Err(RapierError::InvalidShape(_))
        ));
        assert!(matches!(
            world.add_collider(
                body,
                collider(
                    Shape::CapsuleY {
                        half_height: -0.5,
                        radius: 0.5,
                    },
                    0.0,
                )
            ),
            Err(RapierError::InvalidShape(_))
        ));
        assert!(matches!(
            world.add_collider(
                body,
                collider(
                    Shape::ConvexPolygon {
                        points: vec![Vec2 { x: 0.0, y: 0.0 }, Vec2 { x: 1.0, y: 0.0 }],
                    },
                    0.0,
                )
            ),
            Err(RapierError::InvalidShape(_))
        ));
        assert!(matches!(
            world.add_collider(
                body,
                collider(
                    Shape::Polyline {
                        vertices: vec![Vec2 { x: 0.0, y: 0.0 }],
                        closed: false,
                    },
                    0.0,
                )
            ),
            Err(RapierError::InvalidShape(_))
        ));
        assert!(matches!(
            world.add_collider(
                body,
                collider(
                    Shape::Segment {
                        a: Vec2 {
                            x: f32::NAN,
                            y: 0.0,
                        },
                        b: Vec2 { x: 1.0, y: 0.0 },
                    },
                    0.0,
                )
            ),
            Err(RapierError::InvalidShape(_))
        ));
    }
}
