# Vendored assets

`ll4ma_robots_description/meshes/` contains only the 12 meshes referenced by `in_grasp_manipulation/urdf/allegro.urdf`, which is the hand model the planner uses. They were copied from fpte's vendored copy of the lab's `ll4ma_robots_description` (`fpte/curobo_content/robot_assets/ll4ma_robots_description/meshes`, fpte commit `ca6243a`). Upstream is Bitbucket `robot-learning/ll4ma_robots_description`.

`meshes/allegro/link_0.0.stl` is named `link_0.0.STL` in the source; it was renamed so the URDF's `package://` path resolves on case-sensitive filesystems.
