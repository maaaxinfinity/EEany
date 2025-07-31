import sys
import os
# Add the parent directory to Python path
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from realsense.realsense_color import RealsenseColor
from loguru import logger

rs = RealsenseColor()
logger.info(rs.intrinsics_matrix)