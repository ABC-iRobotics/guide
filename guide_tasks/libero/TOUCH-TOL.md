# TOUCH_TOL for LIBERO assets
guide_core's contact predicate uses TOUCH_TOL = 5 mm. Basis (a guess from guide_tasks/libero/assets/*/Payload/Physics.usda, verify in Isaac G3): newton:contactGap is 0 on every collider and no contact or rest offset is set, so resting bodies sit at PhysX's default rest offset 0; the 5 mm covers the visual mesh sitting a little off its box colliders.
