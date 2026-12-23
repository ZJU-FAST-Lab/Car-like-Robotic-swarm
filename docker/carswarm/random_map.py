#!/usr/bin/env python3
"""Publishes the obstacle field of a random scene with the upstream map generator's add_box()."""
import os
import sys

import rospkg
import rospy

import scenes

sys.path.insert(0, os.path.join(rospkg.RosPack().get_path("map_generator"), "src"))
import map_generator_easy as upstream  # noqa: E402


class RandomMap(upstream.map_generator):
    def add_cylinder(self, size, position):
        """The upstream make_map() adds its own fixed obstacles: skip them."""

    def add_box(self, size, position):
        """As above; the boxes of the random scene go through add_scene_box()."""

    def add_scene_box(self, x, y):
        s = scenes.BOX_SIZE
        super().add_box([s, s, s], [x, y, s / 2])


def main():
    node = RandomMap()
    scene, trial = rospy.get_param("/scene/name"), rospy.get_param("/scene/trial")
    for x, y in scenes.get(scene, trial)[2]:
        node.add_scene_box(x, y)
    node.make_map()      # with the two overrides this only packs self.points into a PointCloud2
    while not rospy.is_shutdown():
        node.publish_map()
        node.rate.sleep()


if __name__ == "__main__":
    main()
