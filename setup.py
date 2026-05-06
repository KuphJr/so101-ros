from setuptools import find_packages, setup

package_name = "so101_playground"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
            ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="so101_playground maintainers",
    maintainer_email="dev@example.com",
    description=(
        "Application/control code for the SO-101 arm: thin ROS interface, "
        "motion primitives, and demos."
    ),
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "so101_move_arm_demo = so101_playground.move_arm_demo:main",
            "so101_log_state = so101_playground.log_state:main",
            "so101_move_to_pose = so101_playground.move_to_pose:main",
            "so101_move_over_blocks = so101_playground.move_over_blocks:main",
            "so101_move_vertical = so101_playground.move_vertical:main",
            "so101_set_gripper = so101_playground.set_gripper:main",
            "so101_teach_pose = so101_playground.teach_pose:main",
            "so101_pick_place_fixture = so101_playground.pick_place_fixture:main",
        ],
    },
)
