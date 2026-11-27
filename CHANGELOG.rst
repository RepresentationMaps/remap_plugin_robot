^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package remap_plugin_robot
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
