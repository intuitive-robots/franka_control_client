"""Live view of OpenTac tactile fingers through OpenTacSensor (heatmap + frame rate).

    python examples/view_opentac.py \
        --port tactile_left=/dev/serial/by-id/usb-...-if00 \
        --port tactile_right=/dev/serial/by-id/usb-...-if00 \
        --manifest ../StudydriveDownload-phawdk-chrome-2.0.4.zip

    python examples/view_opentac.py --config configs/tactile_opentac.json   # left + right fingers
    python examples/view_opentac.py --sim            # no hardware

Keys: t = tare (baseline from the next second, nothing touching), b = toggle baseline
subtraction, q / Esc = quit. Close `opentac view` first: one program per port.
"""

from __future__ import annotations

import argparse
import json
import logging
import time

import cv2
import numpy as np

from franka_control_client.tactile import SimTactileSensor, TactileSensor


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=None, help="JSON with manifest + sensors [{name, port}] (configs/tactile_opentac.json)")
    parser.add_argument("--port", action="append", default=[], help="name=/dev/serial/by-id/... (repeat per finger)")
    parser.add_argument("--manifest", default=None, help="manifest.json or design .zip (default: the board's cached one)")
    parser.add_argument("--setup", action="store_true", help="store --manifest on a board that holds no skin")
    parser.add_argument("--sim", action="store_true", help="simulated fingers")
    parser.add_argument("--vmax", type=float, default=4095.0, help="count shown as the hottest colour")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")

    sensors: list[TactileSensor] = []
    if args.config:
        with open(args.config, "r", encoding="utf-8") as f:
            conf = json.load(f)
        args.port = args.port + [f"{c['name']}={c['port']}" for c in conf["sensors"]]
        args.manifest = args.manifest or conf.get("manifest")
    if args.sim:
        sensors = [SimTactileSensor("tactile_left", seed=0), SimTactileSensor("tactile_right", seed=1)]
    else:
        from franka_control_client.tactile import OpenTacSensor

        if not args.port:
            parser.error("give --port name=/dev/serial/by-id/... (or --sim)")
        for spec in args.port:
            name, _, port = spec.partition("=")
            if not port:
                name, port = f"tactile_{len(sensors)}", name
            sensors.append(OpenTacSensor(name, port, manifest=args.manifest, setup_if_missing=args.setup))
    for s in sensors:
        s.start(wait_first_frame_s=5.0)
        print(f"{s}: first frame, shape {s.shape}")

    subtract, last_print = False, 0.0
    try:
        while True:
            tiles = []
            for s in sensors:
                img = s.get_image(subtract_baseline=subtract)
                tile = TactileSensor.colorize(np.clip(img, 0, None), vmax=args.vmax)
                cv2.putText(tile, s.name.replace("tactile_", ""), (2, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 255), 1)
                tiles.append(tile)
                tiles.append(np.zeros((tile.shape[0], 8, 3), np.uint8))
            cv2.imshow("OpenTac", np.hstack(tiles[:-1]))
            if time.time() - last_print > 1.0:
                last_print = time.time()
                print("  ".join(
                    f"{s.name}: {s.rate_hz:5.1f} Hz max {s.get_image(subtract).max():6.0f}" for s in sensors
                ) + ("  (baseline removed)" if subtract else ""))
            key = cv2.waitKey(10) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("t"):
                for s in sensors:
                    s.tare(1.0)
                subtract = True
                print("tared")
            if key == ord("b"):
                subtract = not subtract
    finally:
        for s in sensors:
            s.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
