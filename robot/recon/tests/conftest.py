import os
import sys

os.environ.setdefault("TELEOP_RECON_DEVICE", "cpu")
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
