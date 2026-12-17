"""Launch file for the side scan sonar acquisition node.

Standalone usage:
    ros2 launch blueboat_sss SSS_simple_launch.py
    ros2 launch blueboat_sss SSS_simple_launch.py range_length_mm:=20000 gain_index:=4

Nodes started by this launch file:
- sss_node.py: Acquires sonar data from the two Omniscan 450 SS devices and
  publishes the decoded profiles plus the raw framed packets. Node name
  `side_scan_sonar`; pinging is OFF at startup.

Defaults are the device's best acquisition (20 m, auto-gain, 1200 bins, pulse
0.00125 -- sss_node.py's own declared defaults since 2026-09-28) at
SonarView's ping interval (50 ms, 20 pings/s -- since 2026-10-27).

For the processing/logging node as well, use SSS_processing_launch.py -- that is
the launch file the GCS starts; with its "Sonar: Real" selector it also starts
this driver, so this file is only needed to run the driver by hand.
"""

# ROS isolation (2026-12-11): every process of this launch joins ROS on this PC only,
# whatever the shell that started it says.
import os as _os

_os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
for _var in ("ROS_STATIC_PEERS", "ROS_LOCALHOST_ONLY"):
    _os.environ.pop(_var, None)

from simple_launch import SimpleLauncher

def generate_launch_description():
    sl = SimpleLauncher()

    #sl_will_use_rosbag = sl.declare_arg('will_use_rosbag', default_value=False)

    # ---- sss_node : Acquisition (re-read on every ping enable) ----------------------
    sl_range_start_mm    = sl.declare_arg('range_start_mm',    default_value=0)
    sl_range_length_mm   = sl.declare_arg('range_length_mm',   default_value=20000)
    sl_msec_per_ping     = sl.declare_arg('msec_per_ping',     default_value=50)
    sl_gain_index        = sl.declare_arg('gain_index',        default_value=-1)
    sl_num_results       = sl.declare_arg('num_results',       default_value=1200)
    sl_pulse_len_percent = sl.declare_arg('pulse_len_percent', default_value=0.00125)

    #if not sl.arg('will_use_rosbag'):
    sl.node('blueboat_sss', 'sss_node.py',
            name='side_scan_sonar',
            output='screen',
            parameters={
                'range_start_mm':     sl_range_start_mm,
                'range_length_mm':    sl_range_length_mm,
                'msec_per_ping':      sl_msec_per_ping,
                'gain_index':         sl_gain_index,
                'num_results':        sl_num_results,
                'pulse_len_percent':  sl_pulse_len_percent,
            })

    # The processor is normally started by SSS_processing_launch.py;
    # uncomment to run both from this file instead.
    '''sl.node('blueboat_sss', 'sss_processor_node.py',
            name='sss_processor',
            output='screen',
            )'''

    return sl.launch_description()
