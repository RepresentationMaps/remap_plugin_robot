remap_plugin_robot
==================

A reMap plugin to represent entities related to the robot, such as its presence and its field of view.

Regions
-------

- `<robot>`: a single voxel at `plugin/robot/presence_frame`;
- `gaze_<robot>`: the camera frustum, from `plugin/robot/gaze_frame` along its
  z axis (optical frame), with the field of view of `/camera_info`, from 10 %
  to 100 % of `plugin/robot/fov_length`.

These are *region-only* entities: they are never written as things in the
knowledge base.

Facts
-----

- `<robot> rdf:type Robot`, at start.
- `<robot> oro:sees <X>` (X is in the robot's field of view), for each entity X
  sharing voxels with `gaze_<robot>`, where:
  - other cones (`gaze_*`, the people's gaze from `remap_plugin_faces`) are
    skipped;
  - a head sphere `face_<agent>` (`remap_plugin_faces`) stands for that agent:
    `reachy oro:sees alice`;
  - the robot itself (its presence voxel) is skipped.
- `<robot> oro:looksAt <X>`: at most one X, among the entities the robot
  sees, the one nearest the camera's optical axis within
  `plugin/robot/attention_aperture`.
- `<robot> oro:isIn <X>`, for each entity X sharing the presence voxel
  (region-only entities skipped).

Facts are revised incrementally (`/kb/revise`): each cycle, what stopped
holding is retracted, with the very strings that were asserted, then what is
new is asserted.

### The attention test

The same as `remap_plugin_faces`'s: the angular offset of an entity from the
optical axis is that of its nearest voxel, read from the map in a narrow cone
around the axis (half-angle `attention_aperture / 2`). It is a read-only
probe, no region is inserted. The smallest offset wins; among the entities the
axis goes through, the nearest one (it occludes the others). People are seen
through their `face_<agent>` sphere, 0.2 m: a larger target than an object's
voxels.

Note that the optical axis is not necessarily where a "look at" skill aims
(e.g. the head's axis, not the camera's).

Parameters
----------

| Parameter | Default | |
|---|---|---|
| `plugin/robot/robot_name` | `robot` | the robot's id in the knowledge base |
| `plugin/robot/gaze_frame` | `camera_optical_frame` | the camera's optical frame |
| `plugin/robot/presence_frame` | `base_link` | where the robot is |
| `plugin/robot/fov_length` | 2.0 | length of the camera frustum region (m) |
| `plugin/robot/attention_aperture` | 0.25 | full aperture of the focus of attention, around the optical axis (rad): `oro:looksAt` |

Subscribes to `/camera_info` (once) for the camera's field of view.
