//! Фаза 5: фильтры коллизий Jolt. Отклонённая пара не попадает ни в пары
//! бродфазы, ни в пробуждение, ни в многообразия compound-детей.

use std::cell::Cell;
use std::rc::Rc;

use fulcrum::{
    BodyCreationSettings, BodyId, BoxShape, BroadPhaseLayer, CollisionGroup, CompoundChild, Fixed,
    GroupFilter, GroupFilterTable, MotionType, ObjectLayerPairFilter, ObjectLayerPairFilterTable,
    ObjectVsBroadPhaseLayerFilter, PhysicsSystem, Quat, Shape, SphereShape, Vec3,
};

fn overlapping_pair(
    world: &mut PhysicsSystem,
    layer_a: u16,
    layer_b: u16,
    group_a: CollisionGroup,
    group_b: CollisionGroup,
) -> (BodyId, BodyId) {
    let make = |y: f64, layer: u16, group: CollisionGroup| BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::new(Fixed::ZERO, Fixed::from_f64(y), Fixed::ZERO),
        mass: Fixed::ONE,
        shape: BoxShape::new(Vec3::splat(Fixed::from_f64(0.5))).into(),
        object_layer: layer,
        collision_group: group,
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
    };
    let a = world.create_body(&make(0.0, layer_a, group_a));
    let b = world.create_body(&make(0.9, layer_b, group_b));
    (a, b)
}

fn pair_exists(world: &PhysicsSystem, a: BodyId, b: BodyId) -> bool {
    let mut pairs = Vec::new();
    world.collect_pairs(&mut pairs);
    pairs.iter().any(|p| (p.a == a && p.b == b) || (p.a == b && p.b == a))
}

#[test]
fn object_layer_pair_filter_drops_pairs_before_narrow_phase() {
    let mut world = PhysicsSystem::new();
    let (a, b) = overlapping_pair(&mut world, 0, 1, CollisionGroup::INVALID, CollisionGroup::INVALID);

    let mut table = ObjectLayerPairFilterTable::new(2);
    table.enable_collision(0, 0);
    table.enable_collision(1, 1);
    world.set_object_layer_pair_filter(table.clone());
    assert!(!pair_exists(&world, a, b), "разные слои должны быть запрещены");
    assert!(world.collect_manifolds().is_empty());

    table.enable_collision(0, 1);
    world.set_object_layer_pair_filter(table);
    assert!(pair_exists(&world, a, b), "после включения пара должна появиться");
    assert_eq!(world.collect_manifolds().len(), 1);
}

#[test]
fn object_vs_broad_phase_filter_prunes_static_tree() {
    struct NoStatic;
    impl ObjectVsBroadPhaseLayerFilter for NoStatic {
        fn should_collide(&self, _: u16, layer: BroadPhaseLayer) -> bool {
            layer != BroadPhaseLayer::Static
        }
    }

    let mut world = PhysicsSystem::new();
    let (a, b) = overlapping_pair(&mut world, 0, 0, CollisionGroup::INVALID, CollisionGroup::INVALID);
    let a_id = a;
    world.bodies.get_mut(a).motion_type = MotionType::Static;
    world.bodies.get_mut(a).motion = None;
    assert!(pair_exists(&world, a_id, b), "без фильтра static/dynamic пара есть");

    world.set_object_vs_broad_phase_filter(NoStatic);
    assert!(!pair_exists(&world, a_id, b), "static-дерево отсекается фильтром");
}

#[test]
fn object_vs_broad_phase_filter_is_directional() {
    struct LayerZeroToMoving;
    impl ObjectVsBroadPhaseLayerFilter for LayerZeroToMoving {
        fn should_collide(&self, object_layer: u16, layer: BroadPhaseLayer) -> bool {
            layer == BroadPhaseLayer::Moving && object_layer == 0
        }
    }

    // Jolt проверяет только активное тело: каноническая сторона со слоем 0
    // разрешает moving-дерево, поэтому пара проходит.
    let mut world = PhysicsSystem::new();
    let (a, b) = overlapping_pair(&mut world, 0, 1, CollisionGroup::INVALID, CollisionGroup::INVALID);
    world.set_object_vs_broad_phase_filter(LayerZeroToMoving);
    assert!(pair_exists(&world, a, b));

    // Поменяли порядок создания — канонической стороной стал слой 1.
    let mut swapped = PhysicsSystem::new();
    let (first, second) =
        overlapping_pair(&mut swapped, 1, 0, CollisionGroup::INVALID, CollisionGroup::INVALID);
    swapped.set_object_vs_broad_phase_filter(LayerZeroToMoving);
    assert!(
        !pair_exists(&swapped, first, second),
        "направленный фильтр зависит от активной стороны"
    );
}

#[test]
fn group_filter_disables_selected_subgroups() {
    let mut world = PhysicsSystem::new();
    let (a, b) = overlapping_pair(
        &mut world,
        0,
        0,
        CollisionGroup::new(7, 0),
        CollisionGroup::new(7, 1),
    );
    assert!(pair_exists(&world, a, b), "таблица по умолчанию разрешает все подгруппы");

    let mut table = GroupFilterTable::new(2);
    table.disable_collision(0, 1);
    world.set_group_filter(table);
    assert!(!pair_exists(&world, a, b));
    assert!(world.collect_manifolds().is_empty());

    let (c, d) = overlapping_pair(
        &mut world,
        0,
        0,
        CollisionGroup::new(8, 0),
        CollisionGroup::new(9, 1),
    );
    assert!(pair_exists(&world, c, d), "разные group id не фильтруются");
}

#[test]
fn filtered_pair_does_not_wake_a_sleeping_body() {
    fn run(block: bool) -> bool {
        let mut world = PhysicsSystem::new();
        let (sleeping, active) =
            overlapping_pair(&mut world, 0, 1, CollisionGroup::INVALID, CollisionGroup::INVALID);
        world.bodies.get_mut(sleeping).is_active = false;

        if block {
            let table = ObjectLayerPairFilterTable::new(2);
            world.set_object_layer_pair_filter(table);
        } else {
            let mut table = ObjectLayerPairFilterTable::new(2);
            table.enable_collision(0, 1);
            world.set_object_layer_pair_filter(table);
        }
        world.step();
        let _ = active;
        world.bodies.get(sleeping).is_active
    }

    assert!(!run(true), "отфильтрованная пара не будит тело");
    assert!(run(false), "разрешённая пара будит тело");
}

#[test]
fn filtered_compound_pair_emits_no_manifolds() {
    let mut world = PhysicsSystem::new();
    let handle = world.create_static_compound(&[CompoundChild::new(
        BoxShape::from_extent(Vec3::splat(Fixed::ONE)).into(),
        Vec3::zero(),
        Quat::identity(),
    )]);
    let compound = world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Static,
        shape: Shape::StaticCompound(handle),
        object_layer: 0,
        position: Vec3::zero(),
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        mass: Fixed::ONE,
        collision_group: CollisionGroup::INVALID,
    });
    let sphere = world.create_body(&BodyCreationSettings {
        motion_type: MotionType::Dynamic,
        position: Vec3::new(Fixed::ZERO, Fixed::from_f64(0.9), Fixed::ZERO),
        mass: Fixed::ONE,
        shape: SphereShape::new(Fixed::from_f64(0.5)).into(),
        object_layer: 1,
        rotation: Quat::identity(),
        linear_velocity: Vec3::zero(),
        angular_velocity: Vec3::zero(),
        collision_group: CollisionGroup::INVALID,
    });

    world.set_object_layer_pair_filter(ObjectLayerPairFilterTable::new(2));
    assert!(world.collect_manifolds().is_empty());

    let mut table = ObjectLayerPairFilterTable::new(2);
    table.enable_collision(0, 1);
    world.set_object_layer_pair_filter(table);
    let manifolds = world.collect_manifolds();
    assert_eq!(manifolds.len(), 1);
    assert_eq!(manifolds[0].a, compound, "канон блока 3: Static первее Dynamic");
    assert_eq!(manifolds[0].b, sphere);
}

#[test]
fn collision_group_is_static_configuration_not_part_of_state_hash() {
    let hash_of = |group: CollisionGroup| {
        let mut world = PhysicsSystem::new();
        let (_, _) = overlapping_pair(&mut world, 0, 0, group, CollisionGroup::INVALID);
        world.state_hash()
    };
    assert_eq!(
        hash_of(CollisionGroup::INVALID),
        hash_of(CollisionGroup::new(7, 1)),
        "группа не должна сдвигать golden-хеш тела"
    );
}

#[test]
fn symmetric_filters_are_called_once_per_canonical_pair() {
    struct Counting {
        calls: Rc<Cell<usize>>,
    }

    impl ObjectLayerPairFilter for Counting {
        fn should_collide(&self, _: u16, _: u16) -> bool {
            self.calls.set(self.calls.get() + 1);
            true
        }
    }

    impl GroupFilter for Counting {
        fn can_collide(&self, _: CollisionGroup, _: CollisionGroup) -> bool {
            self.calls.set(self.calls.get() + 1);
            true
        }
    }

    impl ObjectVsBroadPhaseLayerFilter for Counting {
        fn should_collide(&self, _: u16, _: BroadPhaseLayer) -> bool {
            self.calls.set(self.calls.get() + 1);
            true
        }
    }

    let mut world = PhysicsSystem::new();
    let (a, b) = overlapping_pair(&mut world, 0, 1, CollisionGroup::INVALID, CollisionGroup::INVALID);
    let pair_calls = Rc::new(Cell::new(0));
    let directed_calls = Rc::new(Cell::new(0));
    world.set_object_layer_pair_filter(Counting { calls: pair_calls.clone() });
    world.set_group_filter(Counting { calls: pair_calls.clone() });
    world.set_object_vs_broad_phase_filter(Counting { calls: directed_calls.clone() });

    let mut pairs = Vec::new();
    world.collect_pairs(&mut pairs);
    assert_eq!(pairs.len(), 1);
    assert_eq!(pair_calls.get(), 2, "pair + group: по одному вызову на пару");
    assert_eq!(directed_calls.get(), 1, "направленный фильтр: один вызов");
    let _ = (a, b);
}
