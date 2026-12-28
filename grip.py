"""
Send the grip servo (or any joint) straight to a number, from PowerShell.

    py -3.14-64 grip.py 110          grip servo to 110
    py -3.14-64 grip.py 30           grip servo to 30
    py -3.14-64 grip.py b 90         another joint: b s u e w g, then the number
    py -3.14-64 grip.py              only show where the Arduino says every joint is

It talks to the arm's program on the Pi (the tab with arm_fast.py must be running), the same way the page does,
and prints what the Arduino answered - so you see whether the command arrived.
"""
import json
import sys
import time
import urllib.error
import urllib.request

URL = "http://localhost:8000"


def call(path, data=None):
    req = urllib.request.Request(URL + path, data=None if data is None else json.dumps(data).encode(),
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=5) as f:
        return json.loads(f.read().decode())


def arm():
    return call("/api/state")["arm"]


def show(st):
    pos = st.get("pos", {})
    print("   the Arduino says:  " + "   ".join(f"{j} {pos.get(j, '?')}" for j in ("base", "shoulder", "upper", "elbow", "wrist", "grip")))


def main():
    args = sys.argv[1:]
    try:
        st = arm()
    except (urllib.error.URLError, OSError) as e:
        raise SystemExit(f"The arm's program on the Pi is not answering at {URL} ({e}).\n"
                         "Is the tab with  ~/armenv/bin/python arm_fast.py  still running?")
    if not st.get("connected"):
        raise SystemExit("The Pi answers, but the Arduino is not connected to it (USB cable?).")
    if not args:
        show(st)
        return
    if len(args) == 1 and args[0].lstrip("-").isdigit():
        cmd = f"g {int(args[0])}"
    elif len(args) == 2 and args[0] in ("b", "s", "u", "e", "w", "g") and args[1].lstrip("-").isdigit():
        cmd = f"{args[0]} {int(args[1])}"
    else:
        raise SystemExit("Like this:   py -3.14-64 grip.py 110      or      py -3.14-64 grip.py b 90")
    before = list(st.get("log", []))
    print(f"sending:  {cmd}")
    try:
        call("/api/cmd", {"cmd": cmd})
    except urllib.error.HTTPError as e:
        raise SystemExit("The arm is busy - wait, or press STOP on the page." if e.code == 409 else f"The Pi refused it ({e.code}).")
    t0 = time.time()
    while time.time() - t0 < 12:
        time.sleep(0.2)
        st = arm()
        if not st.get("busy") and time.time() - t0 > 0.6:
            break
    for line in st.get("log", []):
        if line not in before:
            print("   " + line)
    show(st)
    want = int(cmd.split()[1])
    name = {"b": "base", "s": "shoulder", "u": "upper", "e": "elbow", "w": "wrist", "g": "grip"}[cmd[0]]
    got = st.get("pos", {}).get(name)
    if got != want:
        print(f"   NOTE: asked for {want}, the Arduino stands at {got}: its own limit for this joint stops it there.")
    else:
        print(f"   The Arduino has moved its {name} signal to {want}. If the servo itself did not move, it is the plug or the power.")


if __name__ == "__main__":
    main()
