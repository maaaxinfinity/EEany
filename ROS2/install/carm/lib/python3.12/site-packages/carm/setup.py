from setuptools import setup, find_packages

setup(
    name="eaa",
    version="0.1",
    packages=find_packages(),
    install_requires=[
        "pyrealsense2",
        "opencv-python",
        "numpy",
        "loguru",
    ],
) 