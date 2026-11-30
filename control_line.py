#!/usr/bin/python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.executors import ExternalShutdownException
from amsagv.ams import Node, qos_cmd, qos_sensor, qos_event
from geometry_msgs.msg import Twist
from amsagv_msgs.msg import LineStamped, TagStamped
from math import pi, sin, cos, isnan
from amsagv.agvapi import Agv, find_line_edges
from amsagv.world import MTAG
from amsagv_msgs.msg import ActionsStamped


def main():
    tag = None

    vmax = 0.3
    vcmd = 0.1
    err = 0.0
    Kp = 2.0
    offset = 0.43135

    actions = ["none"]
    active_node = None

    def handle_actions(msg):
        nonlocal actions, active_node
        print(msg)
        actions = msg.actions
        active_node = actions[0].action

    # Handle line sensor
    def handle_line(msg):
        # print(msg.line.left, msg.line.right)

        if isnan(msg.line.right):
            return

        nonlocal vmax, err, Kp, vcmd, actions, active_node
        v, w, follows_side = 0.0, 0.0, 0
 
        if active_node is not None:
            print(action_node)
            if active_node[0] == "left":
                follows_side = 1
            elif active_node[0] == "right":
                follows_side = -1
            else:
                follows_side = 0

        v = vcmd
        err = msg.line.right + follows_side * offset   # side we get from path planning (+1 for left, -1 for right)
        w = Kp * err

        #print('(v = {:.4f}, w = {:.4f} | err = {:.4f} - {:.4f} {:.4f})'.format(v, w, err, msg.line.left, msg.line.right))
        
        # Velocity commands message
        msg_cmd_vel = Twist()
        msg_cmd_vel.linear.x = v
        msg_cmd_vel.angular.z = w
        # Publish velocity commands
        pub_cmd_vel.publish(msg_cmd_vel)


    # Handle tag message
    def handle_tag(msg):
        nonlocal tag, actions, active_node
        tag = MTAG.get(msg.tag.id, None)
        print(f'New tag: {msg.tag.id} -> {tag}')
        print(active_node)
        if active_node is not None:
            if tag == active_node[1]:
                actions = actions[1:]
                active_node = actions[0].action

    rclpy.init()
    node = Node('control_line')
    
    try:
        # Velocity commands publisher.
        pub_cmd_vel = node.create_publisher(Twist, 'cmd_vel', qos_cmd)
        # Line sensor subscriber
        sub_line = node.create_subscription(LineStamped, 'line', handle_line, qos_sensor)
        # Tag subscriber
        sub_tag = node.create_subscription(TagStamped, 'tag', handle_tag, qos_event)
        # Tag actions
        node.create_subscription(ActionsStamped, 'path_actions', handle_actions, 1)

        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()



if __name__ == '__main__':
    main()
