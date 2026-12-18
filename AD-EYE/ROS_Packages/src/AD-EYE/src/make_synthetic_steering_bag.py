#!/usr/bin/env python
"""Make offline steering test input from recorded /sending_angle feedback."""
from __future__ import print_function

import argparse
import math
import os


ACCELERATION_TOPIC = "/acceleration_requested_phy"
FEEDBACK_TOPIC = "/sending_angle"
STEERING_TOPIC = "/steering_requested_phy"


def steering_from_feedback(value, feedback_sign=-1):
    """Current sending_angle reverses the CAN angle for display; undo that here."""
    if math.isnan(value) or math.isinf(value):
        raise ValueError("Steering feedback must be a finite number")
    if feedback_sign not in (-1, 1):
        raise ValueError("Feedback sign must be -1 or 1")
    # Both feedback and physical requests use radians. Do not convert to degrees.
    return feedback_sign * value


def replay_messages(messages, make_float64, feedback_sign=-1):
    """Keep the original timing and acceleration; replace feedback with test input."""
    for topic, message, stamp in messages:
        if topic not in (ACCELERATION_TOPIC, FEEDBACK_TOPIC):
            continue
        if message._type != "std_msgs/Float64":
            raise ValueError("Expected std_msgs/Float64 on " + topic)
        if topic == FEEDBACK_TOPIC:
            yield STEERING_TOPIC, make_float64(data=steering_from_feedback(message.data, feedback_sign)), stamp
        else:
            yield topic, message, stamp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input_bag")
    parser.add_argument("output_bag")
    parser.add_argument("--feedback-sign", type=int, choices=(-1, 1), default=-1,
                        help="-1 undoes the current GUI feedback sign; use 1 only for older feedback already using the request sign")
    args = parser.parse_args()
    input_path = os.path.realpath(args.input_bag)
    output_path = os.path.realpath(args.output_bag)
    if input_path == output_path or os.path.exists(output_path):
        parser.error("Choose a new output filename; existing files are never overwritten")

    import rosbag
    from std_msgs.msg import Float64

    counts = {ACCELERATION_TOPIC: 0, STEERING_TOPIC: 0}
    steering_min, steering_max = float("inf"), -float("inf")
    with rosbag.Bag(input_path, "r") as source:
        topics = [ACCELERATION_TOPIC, FEEDBACK_TOPIC]
        # Validate both streams before creating a file. Never replace bad samples with zero.
        try:
            for topic, message, stamp in replay_messages(source.read_messages(topics=topics), Float64, args.feedback_sign):
                counts[topic] += 1
                if topic == STEERING_TOPIC:
                    steering_min = min(steering_min, message.data)
                    steering_max = max(steering_max, message.data)
        except ValueError as error:
            parser.error(str(error))
        if not all(counts.values()):
            parser.error("The bag must contain both /sending_angle and /acceleration_requested_phy messages")
        # Reserve a new filename so another file is not accidentally overwritten.
        descriptor = os.open(output_path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        os.close(descriptor)
        with rosbag.Bag(output_path, "w") as target:
            for topic, message, stamp in replay_messages(source.read_messages(topics=topics), Float64, args.feedback_sign):
                target.write(topic, message, stamp)
    print("Created: " + output_path)
    print("Copied %d acceleration messages unchanged; generated %d steering messages from feedback." %
          (counts[ACCELERATION_TOPIC], counts[STEERING_TOPIC]))
    print("Original message timestamps preserved; feedback sign multiplier: %d." % args.feedback_sign)
    print("Generated steering range: %.6f to %.6f rad (%.2f to %.2f degrees)." %
          (steering_min, steering_max, math.degrees(steering_min), math.degrees(steering_max)))
    if max(abs(steering_min), abs(steering_max)) > math.radians(35):
        print("WARNING: Some samples exceed the proxy's default 35-degree input range. Values were NOT clipped.")
    print("OFFLINE TEST INPUT ONLY. Feedback-derived steering is not the original planner command.")
    print("The output contains only the two command topics, not the original sensor/feedback data.")


if __name__ == "__main__":
    main()
