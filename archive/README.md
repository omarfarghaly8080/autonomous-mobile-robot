# Earlier workspace snapshot

`desktop-workspace/src` preserves the earlier ROS 2 packages from the Desktop workspace, including the two original Gazebo worlds. The separate world backups match those files byte for byte. Colcon skips this archive so it discovers the current packages under the repository's top-level `src`.
