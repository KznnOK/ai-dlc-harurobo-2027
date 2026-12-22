from setuptools import find_packages, setup

package_name = "harurobo_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ai-dlc-harurobo-2027",
    maintainer_email="noreply@github.com",
    description="4-wheel 45-deg omni kinematics and Area 2 autonomous navigator for Kansai Harurobo 2027.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "area2_navigator = harurobo_control.area2_navigator_node:main",
        ],
    },
)
