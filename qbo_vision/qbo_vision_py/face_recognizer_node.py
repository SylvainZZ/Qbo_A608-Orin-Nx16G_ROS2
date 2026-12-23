#!/usr/bin/env python3
"""Retired experimental ArcFace entry point.

The canonical recognizer is face_recognition_node (SFace). This legacy
entry point must not download models or capture unknown people implicitly.
"""


def main(args=None):
    print("Experimental Python face recognizer disabled; use face_recognition_node.")
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
