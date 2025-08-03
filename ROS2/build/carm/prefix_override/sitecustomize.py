import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/swpu/Desktop/workspace/Control-test/ROS2/install/carm'
