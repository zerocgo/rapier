#[scarf::bridge]
#[allow(clippy::needless_pass_by_value)]
pub mod rapier {
    use std::sync::{Mutex, PoisonError};

    use rapier2d::dynamics::{
        CCDSolver, ImpulseJointSet, IntegrationParameters, IslandManager, MultibodyJointSet,
        RigidBody, RigidBodyBuilder, RigidBodyHandle as RapierBodyHandle, RigidBodySet,
        RigidBodyType, SoftBodySet,
    };
    use rapier2d::geometry::{
        ColliderBuilder, ColliderHandle as RapierColliderHandle, ColliderSet, DefaultBroadPhase,
        NarrowPhase, Ray,
    };
    use rapier2d::math::{Pose, Vector};
    use rapier2d::pipeline::{PhysicsPipeline, QueryFilter};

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

    #[scarf(export)]
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum BodyType {
        Dynamic,
        Fixed,
        KinematicPositionBased,
        KinematicVelocityBased,
    }

    #[scarf(export)]
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub enum Shape {
        Ball { radius: f32 },
        Cuboid { half_width: f32, half_height: f32 },
        CapsuleY { half_height: f32, radius: f32 },
    }

    #[scarf(export)]
    #[derive(Clone, Debug, PartialEq, Eq)]
    pub enum RapierError {
        InvalidBody,
        InvalidCollider,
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
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct ColliderDesc {
        pub shape: Shape,
        pub density: f32,
        pub friction: f32,
        pub restitution: f32,
        pub is_sensor: bool,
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
        gravity: Vector,
    }

    impl WorldState {
        fn new(gravity: Vec2) -> Self {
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
                &(),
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

    fn build_collider(desc: ColliderDesc) -> Result<ColliderBuilder, RapierError> {
        let builder = match desc.shape {
            Shape::Ball { radius } => {
                if !radius.is_finite() || radius <= 0.0 {
                    return Err(RapierError::InvalidShape(
                        "ball radius must be finite and positive".to_string(),
                    ));
                }
                ColliderBuilder::ball(radius)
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
                ColliderBuilder::cuboid(half_width, half_height)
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
                ColliderBuilder::capsule_y(half_height, radius)
            }
        };

        Ok(builder
            .density(desc.density)
            .friction(desc.friction)
            .restitution(desc.restitution)
            .sensor(desc.is_sensor))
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
        pub fn body_count(&self) -> usize {
            let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
            state.bodies.len()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::rapier::{
        BodyHandle, BodyState, BodyType, ColliderDesc, RapierError, RigidBodyDesc, Shape, Vec2,
        World,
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

    fn ball_collider(radius: f32, restitution: f32) -> ColliderDesc {
        ColliderDesc {
            shape: Shape::Ball { radius },
            density: 1.0,
            friction: 0.5,
            restitution,
            is_sensor: false,
        }
    }

    fn box_collider(half_width: f32, half_height: f32, restitution: f32) -> ColliderDesc {
        ColliderDesc {
            shape: Shape::Cuboid {
                half_width,
                half_height,
            },
            density: 1.0,
            friction: 0.5,
            restitution,
            is_sensor: false,
        }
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
                ColliderDesc {
                    shape: Shape::CapsuleY {
                        half_height: -0.5,
                        radius: 0.5,
                    },
                    density: 1.0,
                    friction: 0.5,
                    restitution: 0.0,
                    is_sensor: false,
                }
            ),
            Err(RapierError::InvalidShape(_))
        ));
    }
}
