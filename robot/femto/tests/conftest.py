import os
import sys

# The tools are plain scripts in robot/femto (run as python3 robot/femto/<tool>.py): import them from there.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
