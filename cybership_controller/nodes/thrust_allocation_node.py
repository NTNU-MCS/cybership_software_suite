#!/usr/bin/env python3

import rclpy
import rclpy.executors
import rclpy.node

import argparse

import cybership_utilities.utilities
from cybership_controller.allocation import drillship, enterprise, voyager


class ForceControllerManager():

    def __init__(self):

        self.vessel_model: str = None

        parser = argparse.ArgumentParser()
        parser.add_argument("--vessel-model", type=str, choices=cybership_utilities.utilities.VESSEL_MODELS, required=True)
        self.args, _ = parser.parse_known_args()

    def initialize(self) -> rclpy.node.Node:

        if self.args.vessel_model == cybership_utilities.utilities.VESSEL_MODEL_VOYAGER:
            return voyager.ForceControllerROS()

        elif self.args.vessel_model == cybership_utilities.utilities.VESSEL_MODEL_ENTERPRISE:
            return enterprise.ForceControllerROS()

        elif self.args.vessel_model == cybership_utilities.utilities.VESSEL_MODEL_DRILLSHIP:
            return drillship.ForceControllerROS()

        return None


def main(args=None):
    rclpy.init(args=args)

    manager = ForceControllerManager()

    node = manager.initialize()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
