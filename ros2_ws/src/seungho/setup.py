from glob import glob

from setuptools import setup

NODES = ["odom_tf_node", "terrain_node", "explore_node", "detect_fuse_node", "mission_node", "eval_node", "leg_odom_node"]

setup(
    name="seungho",
    version="0.1.0",
    packages=["seungho"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/seungho"]),
        ("share/seungho", ["package.xml"]),
        ("share/seungho/launch", glob("launch/*.py")),
        ("share/seungho/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [f"{n} = seungho.{n}:main" for n in NODES]},
)
