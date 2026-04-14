import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/mnt/c/Users/ihsan/OneDrive/Desktop/Yol Takip Robotu/install/line_follower_pkg'
