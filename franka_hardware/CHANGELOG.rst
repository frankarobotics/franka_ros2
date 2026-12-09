^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package franka_hardware
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------

* feat: default async real-hardware macros (FR3, FR3 Duo, TMR, Mobile FR3 Duo) to ``self_paced``
  (automatically falling back to ``detached`` when built against ``realtime_tools < 3.15.0`` or a
  ``hardware_interface`` without ``self_paced``) and fake-hardware async to ``detached``
* feat: host the ros2_control xacro macro library and per-robot ros2_control configs (moved from franka_description); composition wrappers added in franka_bringup
* feat: add ForceTorqueSensor to the ros2_control xacro exposing K_F_ext_hat_K (force.x/y/z, torque.x/y/z)
* fix: disable async ``print_warnings`` in ``franka_hardware`` xacros to keep per-cycle
  missed/catch-up warning logging off the controller-manager RT thread while keeping
  ``self_paced`` 100 us CPU protection active (overruns remain visible in hardware periodicity
  statistics).
* fix: recover from a ``franka::ControlException`` without restarting the ROS 2 control node;
  keep state broadcasters lifecycle-active; one update cycle may publish the pre-fault /
  frozen sample after ``read()`` latches, then the controller-manager update thread blocks
  for the approximately two-second braking stop and topic publication pauses; after the
  block, inactive-state reads resume and publish the live reflex state; re-activate only
  the command controller, and stop the robot once during recovery
* refactor: Migrate ``FrankaHardwareInterface`` off deprecated ``Handle`` export API. Joint state
  interfaces are now exported from the URDF declarations rather than unconditionally: on real TMR
  hardware, ``tmrv0_2_joint_{0,1,2,3}/effort`` are no longer exported, custom URDFs omitting a
  joint state interface no longer export it, and declaring an unsupported joint state or command
  interface fails ``on_init()``.

1.0.0 (2025-01-22)
------------------
