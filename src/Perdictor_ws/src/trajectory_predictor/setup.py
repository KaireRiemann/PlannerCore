from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(
    packages=["perdictor", "perdictor.core", "perdictor.io", "perdictor.training", "perdictor.runtime",
              "perdictor.simulation", "perdictor.frontend"],
    package_dir={"": "src"},
))
