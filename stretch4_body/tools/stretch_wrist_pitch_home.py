#!/usr/bin/env python3
import threading
import argparse
import sys
import stretch4_body.core.hello_utils as hu
hu.print_stretch_re_use()

parser=argparse.ArgumentParser(description='Calibrate the wrist_pitch position by moving to a hardstop')
parser.add_argument("-d", "--direct", help="Use direct API (no server)", action="store_true")
args=parser.parse_args()

if not args.direct:
    from stretch4_body.robot.robot_client import WristPitchClient as WristPitch
else:
    from stretch4_body.subsystem.end_of_arm.wrist_pitch import WristPitch

w=WristPitch()
if not w.startup():
    print('Homing FAILED: unable to start up')
    sys.exit(1)
success = w.home()
w.stop()
print('Homing successful' if success else 'Homing FAILED')
if not success:
    sys.exit(1)
