"""Integration tests run on their own ROS domain, so a running simulation (or CI's other jobs)
cannot answer their service calls or publish into them."""
import os

os.environ.setdefault('ROS_DOMAIN_ID', str(100 + os.getpid() % 100))
