from setuptools import find_packages, setup

package_name = "walkie_workshop"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="EIC RoboCup",
    maintainer_email="workshop@eic-robocup.local",
    description="Walkie4 beginner workshop assignment (Python)",
    license="MIT",
    entry_points={
        "console_scripts": [
            "starter_node = walkie_workshop.starter_node:main",
            "benchmark_node = walkie_workshop.benchmark_node:main",
        ],
    },
)
