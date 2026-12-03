#!/usr/bin/env python3
"""查询 K19 状态或触发一次 Wi-Fi 快门。"""
import argparse
import errno
import json
import sys
from contextlib import closing

from k19_camera import CaptureUnknown, K19Camera


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("status", "version", "capture"))
    parser.add_argument("--host", default="192.168.33.1", help="相机 IPv4 地址")
    options = parser.parse_args(argv)
    try:
        with closing(K19Camera(options.host)) as camera:
            if options.action == "status":
                result = camera.status().snapshot()
            elif options.action == "version":
                result = {"firmware": camera.version()}
            else:
                result = camera.capture()
    except CaptureUnknown as error:
        print(str(error), file=sys.stderr)
        return 2
    except OSError as error:
        if error.errno == errno.EADDRINUSE:
            error = "本机 UDP 20001 已被占用，请先退出其他 K19 控制程序。"
        print(str(error), file=sys.stderr)
        return 1
    except (RuntimeError, ValueError) as error:
        print(str(error), file=sys.stderr)
        return 1
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
