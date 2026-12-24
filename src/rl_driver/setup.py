from glob import glob

from setuptools import find_packages, setup

package_name = "rl_driver"

setup(
    name=package_name,
    version="0.6.2",
    packages=find_packages(exclude=["test", "test_offline"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/models", glob("models/*.onnx")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="iclab",
    maintainer_email="iclab@todo.todo",
    description="小人型 RL 策略實機部署（v6.x）",
    license="TODO",
    entry_points={
        "console_scripts": [
            "rl_driver_node = rl_driver.rl_driver_node:main",
            "rl_policy = rl_driver.policy_node:main",
            "rl_check = rl_driver.check_node:main",
        ],
    },
)
