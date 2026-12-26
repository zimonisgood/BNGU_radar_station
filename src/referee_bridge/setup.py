from setuptools import setup

package = "referee_bridge"
setup(
    name=package, version="0.1.0", packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml"]),
        ("share/" + package + "/config", ["config/referee_bridge_params.yaml"]),
    ],
    tests_require=["pytest"],
    entry_points={"console_scripts": ["referee_bridge = referee_bridge.node:main"]},
)
