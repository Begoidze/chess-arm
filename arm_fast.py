#!/usr/bin/env python3
"""
arm_fast.py - run this on the Raspberry Pi INSTEAD of app.py.

It is app.py, unchanged, plus two extra web addresses:
  /api/run         takes a whole move as a list of command lines and plays them back to back. The chess
                   simulator on the PC uses it, so the arm no longer pauses between the small steps of a move.
  /api/frame.jpg   one clean camera picture, full size, without the boxes drawn on the video.
                   camera_test.py on the PC uses it to see which move was made.
Everything else (video, sliders, STOP) is the same page as before.

Put this file next to app.py on the Pi, then:
    ~/armenv/bin/python arm_fast.py
"""
from flask import jsonify, request

import app as A


@A.app.route("/api/run", methods=["POST"])
def api_run():
    lines = [str(x).strip() for x in request.get_json(force=True).get("lines", []) if str(x).strip()]
    if not lines:
        return jsonify({"ok": False}), 400

    def job(arm):
        for k, cmd in enumerate(lines):
            if not arm.run_cmd(cmd, timeout=40):
                raise RuntimeError(f"line {k + 1} of {len(lines)} failed: '{cmd}'")

    if not A.arm.submit(f"run {len(lines)} lines", job):
        return A.busy_reply()
    return jsonify({"ok": True, "lines": len(lines)})


@A.app.route("/api/frame.jpg")
def api_frame():
    """One clean camera picture, full size, without the boxes drawn on the video (for camera_test.py on the PC)."""
    f = A.cam.latest()
    if f is None:
        return "no picture yet", 503
    ok, jpg = A.cv2.imencode(".jpg", f, [A.cv2.IMWRITE_JPEG_QUALITY, 92])
    if not ok:
        return "could not make the picture", 500
    return A.Response(jpg.tobytes(), mimetype="image/jpeg", headers={"Cache-Control": "no-store"})


if __name__ == "__main__":
    A.main()
