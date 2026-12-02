from setuptools import find_packages, setup

package_name = "vehicle_vision"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/models",
            ["models/clue_crnn_export.onnx", "models/clue_chars.json"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="fizzer",
    maintainer_email="kennethlew001@gmail.com",
    description="TODO: Package description",
    license="TODO: License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "clue_ocr_node = vehicle_vision.clue_ocr_node:main",
            "board_rectifier = vehicle_vision.board_rectifier_node:main",
            "rectify_board_images = vehicle_vision.board_rectification:export_main",
        ],
    },
)
