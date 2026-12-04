import os

from setuptools import find_packages, setup

package_name = "robot_fleet_agent"

# The shared protocol vectors, installed with their folder structure so
# protocol.PROTOCOL_DIR resolves from the install tree as well.
protocol_files = []
for root, _dirs, files in os.walk("protocol/v1"):
    if files:
        protocol_files.append(
            ("share/" + package_name + "/" + root, [os.path.join(root, f) for f in files]))

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        *protocol_files,
    ],
    install_requires=["setuptools"],
    # The live view (robot_fleet_agent/video.py). Optional: without it the
    # robot reports live=false and the rest works. Pinned to the versions
    # whose RTCRtpSender takes its encoder from rtcrtpsender.get_encoder
    # (video.install_bitrate_cap; test_video.py checks it): 1.9 – 1.17.
    extras_require={"video": ["aiortc>=1.9,<1.18"]},
    zip_safe=True,
    maintainer="Enes",
    maintainer_email="enesis@entes.com.tr",
    description="Fleet agent: runs orchadOS orders on the robot's mission_runner.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "fleet_agent = robot_fleet_agent.agent_node:main",
        ],
    },
)
