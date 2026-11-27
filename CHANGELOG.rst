^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package remap_plugin_robot
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.4.0 (2026-11-27)
------------------
* robot: perspective-taking facts without region-only entities
  - `oro:sees`/`oro:isIn` no longer have `gaze_*` regions as objects, and a
    head sphere `face_<agent>` (remap_plugin_faces) stands for the agent:
    `reachy oro:sees alice` (no more `reachy oro:sees face_alice`, from which
    the reasoner inferred types for the regions);
  - the robot never sees itself;
  - `<robot> oro:looksAt <X>`: the one seen entity nearest the camera's
    optical axis, within the new `plugin/robot/attention_aperture` (0.25 rad
    full angle), by a read-only probe of the map's voxels in that cone;
  - incremental revision on the fact strings themselves.
* README: regions, facts, parameters

0.3.0 (2026-11-27)
------------------
* robot: camera frustum length parameter (plugin/robot/fov_length)
  Hard-coded at 2 m before; rebuilt every cycle, its volume dominates the grid
  at fine voxel sizes. Default unchanged (2.0 m).
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Séverin Lemaignan

0.2.2 (2026-08-27)
------------------
* compat lyrical
* Contributors: Séverin Lemaignan

0.2.1 (2025-10-13)
------------------
* Fix ament_auto warning about headers install destination
* Contributors: Noel Jimenez

0.2.0 (2025-06-26)
------------------
* fixed kb attributes using correct oro ones
* Contributors: Lorenzo Ferrini

0.1.0 (2025-04-07)
------------------
* making linters smile
* removed debug logging
* basic README
* revising kb rather than pushing facts
* adding LICENSE and CONTRIBUTING.md
* pushing fov facts
* Initial commit
* Contributors: Lorenzo Ferrini, lorenzoferrini
