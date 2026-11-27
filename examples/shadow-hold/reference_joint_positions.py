"""Independent JointState fingerprint for one MCAP topic.

Uses mcap-ros2-support, not the Reality OS CDR decoder. The digest matches
`joint_position_fingerprint`: samples ordered by log time then sequence,
then topic, a zero byte, each joint name and a zero byte, then little-endian
float64 positions.
"""

import hashlib
import struct
import sys

from mcap_ros2.reader import read_ros2_messages


def fingerprint(path: str, topic: str) -> str:
    rows = []
    for message in read_ros2_messages(path, topics=[topic]):
        rows.append(
            (
                int(message.log_time_ns),
                int(message.sequence_count) if hasattr(message, "sequence_count") else 0,
                list(message.ros_msg.name),
                [float(value) for value in message.ros_msg.position],
            )
        )
    rows.sort(key=lambda row: (row[0], row[1]))
    digest = hashlib.sha256()
    for _log_time, _sequence, names, positions in rows:
        digest.update(topic.encode())
        digest.update(b"\0")
        for name in names:
            digest.update(str(name).encode())
            digest.update(b"\0")
        for value in positions:
            digest.update(struct.pack("<d", value))
    return digest.hexdigest(), len(rows)


def summary(path: str) -> None:
    from mcap.reader import make_reader

    with open(path, "rb") as handle:
        reader = make_reader(handle)
        summary = reader.get_summary()
    if summary is None:
        print("summary absent")
        return
    stats = summary.statistics
    print(f"message_count {stats.message_count if stats else 'absent'}")
    print(
        f"message_start_time {stats.message_start_time if stats else 'absent'} message_end_time {stats.message_end_time if stats else 'absent'}"
    )
    counts = stats.channel_message_counts if stats else {}
    for channel_id, channel in sorted(summary.channels.items(), key=lambda item: item[1].topic):
        schema = summary.schemas.get(channel.schema_id)
        schema_name = schema.name if schema else ""
        schema_encoding = schema.encoding if schema else ""
        print(
            f"channel {channel.topic} schema {schema_name} encoding {schema_encoding} messages {counts.get(channel_id, 0)} message_encoding {channel.message_encoding}"
        )


def main() -> None:
    if len(sys.argv) == 3 and sys.argv[1] == "summary":
        summary(sys.argv[2])
        return
    path, topic = sys.argv[1], sys.argv[2]
    digest, count = fingerprint(path, topic)
    print(f"{digest} {count} {topic}")


if __name__ == "__main__":
    main()
