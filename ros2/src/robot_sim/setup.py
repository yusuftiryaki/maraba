from setuptools import find_packages, setup

package_name = "robot_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/gazebo", [
            "gazebo/empty.sdf", "gazebo/hoverbot.sdf", "gazebo/bridge.yaml",
        ]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Enes",
    maintainer_email="enesis@entes.com.tr",
    description="Hardware-free kinematic world with ground truth, fake IMU and fake GPS.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sim_node = robot_sim.sim_node:main",
            "edge_expert = robot_sim.edge_expert_node:main",
            "edge_batch = robot_sim.edge_batch:main",
            "policy_eval = robot_sim.policy_eval:main",
            "dagger_batch = robot_sim.dagger_batch:main",
            "site_to_sim = robot_sim.site_to_sim:main",
        ],
    },
)
