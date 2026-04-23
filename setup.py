from setuptools import setup, find_packages

setup(
    name="kwsensor",
    version="1.0.0",
    description="Python SDK for KW Sensor",
    packages=find_packages(),
    include_package_data=True,
    package_data={
        "kwsensor": ["lib/*.so", "lib/*.dll"]
    },
    classifiers=[
        "Programming Language :: Python :: 3",
        "Operating System :: OS Independent",
    ],
    install_requires=[
        "pyserial>=3.4"
    ],
    python_requires='>=3.6',
)
