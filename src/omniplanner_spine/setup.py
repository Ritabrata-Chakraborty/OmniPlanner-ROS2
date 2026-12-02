"""ament_python install of omniplanner_spine."""

from setuptools import find_packages, setup

PACKAGE = "omniplanner_spine"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="omniplanner_spine maintainers",
    maintainer_email="noreply@example.com",
    description="SPINE-style UAV mission loop",
    license="BSD-3-Clause",
    entry_points={"console_scripts": [f"mission_node = {PACKAGE}.mission_node:main"]},
)
