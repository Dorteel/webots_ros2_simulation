from setuptools import find_packages, setup

setup(
    name='webots_browser', version='0.1.0', packages=find_packages(),
    package_data={'webots_browser': ['static/*']},
    data_files=[('share/ament_index/resource_index/packages', ['resource/webots_browser']),
                ('share/webots_browser', ['package.xml'])],
    entry_points={'console_scripts': ['webots-browser = webots_browser.server:main']},
    python_requires='>=3.10',
)
