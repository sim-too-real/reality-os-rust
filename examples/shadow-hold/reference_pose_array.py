"""Independent PoseArray fingerprint for one MCAP topic.

Uses mcap-ros2-support, not the Reality OS CDR decoder. The digest matches
`pose_array_fingerprint`: samples ordered by log time then sequence, then
topic, a zero byte, the header frame_id, a zero byte, then each pose as
little-endian float64 x, y, z, qx, qy, qz, qw. Array index is message order.
It is not a link name.
"""

import hashlib
import struct
import sys

from mcap_ros2.reader import read_ros2_messages


def fingerprint(path: str, topic: str) -> tuple[str, int]:
    rows = []
    for message in read_ros2_messages(path, topics=[topic]):
        frame_id = str(message.ros_msg.header.frame_id)
        poses = []
        for pose in message.ros_msg.poses:
            poses.append(
                (
                    float(pose.position.x),
                    float(pose.position.y),
                    float(pose.position.z),
                    float(pose.orientation.x),
                    float(pose.orientation.y),
                    float(pose.orientation.z),
                    float(pose.orientation.w),
                )
            )
        sequence = int(message.sequence_count) if hasattr(message, "sequence_count") else 0
        rows.append((int(message.log_time_ns), sequence, frame_id, poses))
    rows.sort(key=lambda row: (row[0], row[1]))
    digest = hashlib.sha256()
    for _log_time, _sequence, frame_id, poses in rows:
        digest.update(topic.encode())
        digest.update(b"\0")
        digest.update(frame_id.encode())
        digest.update(b"\0")
        for pose in poses:
            for value in pose:
                digest.update(struct.pack("<d", value))
    return digest.hexdigest(), len(rows)


def main() -> None:
    path, topic = sys.argv[1], sys.argv[2]
    digest, count = fingerprint(path, topic)
    print(f"{digest} {count} {topic}")


if __name__ == "__main__":
    main()
