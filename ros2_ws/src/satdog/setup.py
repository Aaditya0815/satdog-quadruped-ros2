from setuptools import setup

setup(
    name="satdog",
    version="0.1.0",
    packages=["satdog"],
    package_data={"satdog": ["web_index.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/satdog"]),
        ("share/satdog", ["package.xml"]),
        ("share/satdog/launch", ["launch/satdog.launch.py"]),
        ("share/satdog/rviz", ["rviz/satdog.rviz"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["web = satdog.web_node:main", "safety = satdog.safety_node:main"]},
)
