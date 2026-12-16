#!/usr/bin/env python3
"""
Live runner for the underwater track detector.

opencv_last.py is written to batch-process a recorded file. This wraps the same
UnderwaterTrackDetector so it can run against a live camera on the companion
computer and stream its two outputs -- decision and path_angle -- to the flight
controller over the UDP link defined in vision_telemetry.py.

The detector class itself is imported untouched, so pulling a newer
opencv_last.py from the vision team does not conflict with this file.

Usage
    python3 run_vision.py                       # camera 0, no window
    python3 run_vision.py --source su_alti.mp4  # replay a file
    python3 run_vision.py --show                # with a preview window
    python3 run_vision.py --port 9100 --host 127.0.0.1

Every processed frame emits exactly one datagram. When the detector reports
"PARKUR BULUNAMADI" (no track found) the datagram carries valid=false and the
receiver treats the angle as unusable -- it does not silently hold the last
good angle, because a stale angle steered into a wall is worse than no angle.
"""

from __future__ import annotations

import argparse
import sys
import time

import cv2

from opencv_last import UnderwaterTrackDetector
from vision_telemetry import (
    DEFAULT_VISION_HOST,
    DEFAULT_VISION_PORT,
    VisionPublisher,
)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--source', default='0',
                   help='camera index or video path (default: 0)')
    p.add_argument('--host', default=DEFAULT_VISION_HOST)
    p.add_argument('--port', type=int, default=DEFAULT_VISION_PORT)
    p.add_argument('--show', action='store_true', help='open a preview window')
    p.add_argument('--width', type=int, default=640)
    p.add_argument('--height', type=int, default=480)
    p.add_argument('--confirm-threshold', type=int, default=4)
    p.add_argument('--end-of-track-frames', type=int, default=10)
    p.add_argument('--quiet', action='store_true',
                   help='do not print a status line each second')
    return p.parse_args(argv)


def open_capture(source: str, width: int, height: int):
    cap = cv2.VideoCapture(int(source)) if source.isdigit() else cv2.VideoCapture(source)
    if not cap.isOpened():
        raise SystemExit(f'Could not open video source {source!r}')
    if source.isdigit():
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    return cap


def main(argv=None) -> int:
    args = parse_args(argv)

    cap = open_capture(args.source, args.width, args.height)
    detector = UnderwaterTrackDetector(
        confirm_threshold=args.confirm_threshold,
        end_of_track_frames=args.end_of_track_frames,
    )
    pub = VisionPublisher(args.host, args.port)

    print(f'Vision telemetry -> udp://{args.host}:{args.port}', file=sys.stderr)

    frames = 0
    last_report = time.time()

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                # A file ended, or the camera dropped. Stop publishing: the
                # receiver's watchdog will see the silence and zero the
                # thrusters, which is the behaviour we want either way.
                print('Video source ended.', file=sys.stderr)
                break

            mask, roi_top = detector.detect_red_track(frame)
            decision, pts = detector.evaluate_decision(mask, roi_top)

            # pts is [] when no usable contour was found this frame.
            valid = bool(pts) and len(pts) >= 7
            path_angle = float(pts[6]) if valid else 0.0

            pub.send(decision, path_angle, valid)
            frames += 1

            if args.show:
                overlay = frame.copy()
                overlay[mask == 255] = (0, 255, 0)
                view = cv2.addWeighted(frame, 0.7, overlay, 0.3, 0)
                cv2.putText(view, f'{decision}  angle={path_angle:+.1f}',
                            (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                            (0, 255, 0) if decision == 'TAKIP' else (0, 0, 255), 2)
                cv2.imshow('vision', view)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break

            now = time.time()
            if not args.quiet and now - last_report >= 1.0:
                print(f'{frames / (now - last_report):5.1f} fps  '
                      f'{decision:<20} angle={path_angle:+6.1f}  valid={valid}',
                      file=sys.stderr)
                frames = 0
                last_report = now
    except KeyboardInterrupt:
        print('\nInterrupted.', file=sys.stderr)
    finally:
        cap.release()
        pub.close()
        if args.show:
            cv2.destroyAllWindows()

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
