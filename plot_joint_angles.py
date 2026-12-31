"""Plot the IMU angular velocity about Z from the original workstation bag path."""

import matplotlib.pyplot as plt
from pathlib import Path
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

bagpath = Path("/home/student_pm/armlab-f-24-group-3/launch/rosbag2_2024_09_10-14_21_43")

typestore = get_typestore(Stores.ROS2_FOXY)

timestamps = []
angular_velocities = []

with AnyReader([bagpath], default_typestore=typestore) as reader:
    connections = [x for x in reader.connections if x.topic == "/imu_raw/Imu"]

    for connection, timestamp, rawdata in reader.messages(connections=connections):
        msg = reader.deserialize(rawdata, connection.msgtype)

        timestamps.append(timestamp)
        angular_velocities.append(msg.angular_velocity.z)

timestamps = [(t - timestamps[0]) / 1e9 for t in timestamps]

plt.figure()
plt.plot(timestamps, angular_velocities, label="Angular Velocity (Z-axis)")
plt.xlabel("Time (seconds)")
plt.ylabel("Angular Velocity (rad/s)")
plt.title("IMU Angular Velocity Over Time")
plt.legend()
plt.grid(True)
plt.show()
