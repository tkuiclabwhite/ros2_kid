from setuptools import find_packages, setup

package_name = 'strategy'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('lib/python3.10/site-packages/strategy/mar',
            ['strategy/mar/best.engine',
            'strategy/mar/best.onnx']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='iclab',
    maintainer_email='keninhuang920517@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'api = strategy.API:main',
            'ar  = strategy.ar.ar:main',
            'bb  = strategy.bb.bb:main',
            'sp  = strategy.sp.sp:main',
            'sp_yolo = strategy.sp.sp_yolo_node:main',   # 短跑 YOLO 藍紅球辨識節點
            'obs = strategy.obs.obs:main',
            'sr  = strategy.sr.sr:main',      # 斯巴達：sr [lc|bm]，不加預設 lc
            'rc  = strategy.rc.rc:main',      # 攀岩
            'wl  = strategy.wl.wl:main',
            'mar = strategy.mar.mar:main',
            'mar1 = strategy.mar.mar1:main',
            'us = strategy.us.us:main',
            'yolo = strategy.mar.ros2_engine_inference:main',
            'yolo2 = strategy.mar.visualization:main',
            'yolo3 = strategy.mar.viz_optimized:main',
            'mar0919 = strategy.mar.strategy_MAR0919:main',
            'testyolo = strategy.mar.test:main',
            'mar2 = strategy.mar.mar2:main',
            'nav = strategy.mar.navigation_node:main',
            'hahafinal = strategy.mar.hahafinal:main',
            'newmar = strategy.mar.newmar:main',
            'mp = strategy.sr.mp:main',
            'wl_tui  = strategy.wl.wl_new:main',
            'us_new = strategy.us.us_new:main',
            'trace = strategy.us.trace_ball_stop:main',
            'us_comm = strategy.us.comm_node:main',
            'compare_accuracy = strategy.mar.compare_accuracy:main',
            'goalkeeper = strategy.us.goalkeeper:main',
            'us_yolo =  strategy.us.yolo_detector_node:main',

            ],
    },
)
