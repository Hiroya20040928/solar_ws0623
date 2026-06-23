import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/mnt/c/Users/user/OneDrive - 和歌山大学/ソーラー/エネマネ/solar_ws0129-main/install/mpc_solarcar'
