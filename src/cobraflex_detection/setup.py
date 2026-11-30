"""Package metadata for the CobraFlex object detector."""

from glob import glob
import os

from setuptools import find_packages, setup


package_name = "cobraflex_detection"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Samuel Sanchez",
    maintainer_email="sasamt02@hs-esslingen.de",
    description="Vehicle and traffic-sign detection on the ZED Mini of the CobraFlex.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "object_detector_node = cobraflex_detection.object_detector_node:main",
        ],
    },
)
