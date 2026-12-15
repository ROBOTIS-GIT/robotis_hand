^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package robotis_hand
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.1.1 (2026-12-14)
------------------
* Fixed hand detection to allow hardware-alert responses
* Contributors: Hyunwoo Nam

1.1.0 (2026-12-07)
------------------
* Added bringup scripts for HX5-D20 rev3
* Added robot description files for HX5-D20 rev3
* Updated tactile visualization script for HX5-D20 rev3
* Added tactile sensor topic broadcaster support for HX5-D20 rev3
* Contributors: Hyunwoo Nam

1.0.2 (2026-09-18)
------------------
* Added HX5-D20 rev2 MuJoCo models to robotis_hand_description.
* Contributors: Kiwoong Park

1.0.1 (2026-07-21)
------------------
* Added joints xacro files for HX5-D20
* Contributors: Hyunwoo Nam

1.0.0 (2026-07-01)
------------------
* Set rmw_zenoh_cpp as the default RMW in Docker images
* Contributors: Hyunwoo Nam

0.3.0 (2026-05-08)
------------------
* Added example motion for HX5-D20
* Added keyboard teleop support for HX5-D20
* Contributors: Howon Kim

0.2.0 (2026-05-06)
------------------
* Added total force-based holding controller
* Added tactile visualization script
* Added tactile force arrow markers in RViz
* Contributors: Howon Kim

0.1.1 (2026-04-28)
------------------
* Added VR support for HX5
* Update macro names
* Contributors: Hyunwoo Nam

0.1.0 (2026-04-20)
------------------
* Added tactile sensor topic broadcaster
* Updated controller and input topic names for consistency
* Adjusted HX5 joint2 position limits
* Contributors: Wonho Yun, Howon Kim, Hyunwoo Nam

0.0.3 (2026-03-18)
------------------
* Updated Docker image tag
* Added version print notice to Docker container
* Removed rmw_zenoh from Dockerfile
* Contributors: Hyunwoo Nam

0.0.2 (2026-01-14)
------------------
* Fixed moveit_config srdf files for correct disable_collisions settings
* Fixed robot description files for hx5_d20_rev2
* Contributors: Hyunwoo Nam

0.0.1 (2025-11-27)
------------------
* Added bringup scripts for system initialization
* Added robot description files for visualization and planning
* Added MoveIt for motion planning support
* Contributors: Woojin Wie, Hyunwoo Nam
