"""安装标定菜单、采集与求解入口。 / Install the calibration menu, acquisition and solver commands."""

from setuptools import Extension, setup


setup(
    name="yumi_camera_calibration",
    version="0.1.0",
    packages=["yumi_camera_calibration"],
    ext_modules=[Extension("yumi_calib_collision", ["collision.cpp"], libraries=["fcl", "ccd"],
                           include_dirs=["/usr/include/eigen3"], extra_compile_args=["-std=c++17", "-O2", "-g0"])],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/yumi_camera_calibration"]),
        ("share/yumi_camera_calibration", ["package.xml", "README.md"]),
        ("share/yumi_camera_calibration/config", ["config/calibration.yaml"]),
    ],
    install_requires=["setuptools", "numpy", "scipy", "PyYAML"],
    zip_safe=False,
    maintainer="Terry",
    maintainer_email="terry@localhost",
    description="Stationary-camera YuMi ChArUco calibration",
    license="TODO",
    entry_points={"console_scripts": [
        "cam_calib_main = yumi_camera_calibration.console:main",
        "auto_calibrate = yumi_camera_calibration.automatic:main",
        "collect = yumi_camera_calibration.collector:main",
        "solve = yumi_camera_calibration.offline:main",
    ]},
)
