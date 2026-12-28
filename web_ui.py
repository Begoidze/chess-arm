"""
web_ui.py - the control page in the browser.

Start:   py -3.14-64 control.py real web          (the real arm)
         py -3.14-64 control.py web               (simulator only)
Then everything is on the page http://localhost:8001 (it opens by itself). The page has three parts: on the left the
live camera with a green box drawn on every square (a brighter one, with its name, where the program believes a piece
stands; the last move in yellow), in the middle the board as the program believes it stands, and on the right the big
GO / WAIT sign with four tabs - Game, Manual, Calibrate, Arm. STOP is always at the top right.
  - the board as the program believes it stands (click a piece, then the square it should go to)
  - a box for the commands (point e5, e5 c5, rest, take e2, shift h8 back 3, ...)
  - arrow buttons (or the arrow keys) move the hand one step per press, U / D up and down, O / C open and close the grip
  - STOP, and the camera picture from the Pi next to it
  - "New game": play chess against the arm. You are white; the camera sees your move by itself, the board on the page
    shows where the program believes every piece stands, and whatever it needs from you it asks on the page.
    (Start the program without the word "empty" for that.)
  - "arm plays auto / black / white": the colour that stands on the arm's side. As white the arm moves first, and the
    page's board is turned with it. The board is drawn as you see it from where you stand ("I stand" under the arrows):
    behind the arm = the arm's side is at the bottom, in front of the arm = the arm's side is at the top.
  - "Calibrate again": choose squares on the board; the arm goes to each; if the hand is right press Save, if not move it with the arrows first. Save keeps
    it (board.json, "fix"). Point = closed jaws over an empty square; Pick = open jaws round a piece standing there.
  - on the camera picture: the board's grid with the middle of every square, and "Mark the board's corners".
  - under the camera: the simulator's own picture ("What the simulator does"): every move as the arm is about to make it.
  - "Arm directly": what the Pi's own page on port 8000 had - a slider for every joint, home, open, close, yes, no, all up, a box for lines that
    go straight to the Arduino, the objects its camera sees (with pick), and the arm's own log.
  - "Camera test": both sides are moved by hand and the arm stays at rest. The camera reads every move and makes it
    on the page's board; if it read wrongly, "Wrong" takes it back and you click the move that was really made.
    "Wrong" again takes one more back; "Edit board" lets you stand the pieces on the page as they really are
    and say whose move it is. Every picture of the test is kept in the folder camera_log.
Leave the PowerShell window open while you use the page; Ctrl+C there ends it.
"""
import collections
import json
import queue
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT = 8001
SYMBOL = {"king": "K", "queen": "Q", "rook": "R", "bishop": "B", "knight": "N", "pawn": "P"}

PAGE = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>Chess arm</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="icon" href="data:,">
<style>
  /* The colours come from the robot itself: the green of its base and of the lines it draws, the yellow of its jaws,
     the red of its servos, the plywood and the dark squares of its board. */
  :root {
    --bg: #0f171f; --panel: #16212c; --panel2: #1d2b39; --line: #2b3d50; --text: #e9f0f4; --dim: #8da2b3;
    --green: #3dff8f; --green2: #1f9d57; --yellow: #ffd60a; --red: #e5383b; --cyan: #4cc9f0;
    --ply: #e3c896; --ply2: #b99560; --graphite: #4b535a;
    --sq: clamp(38px, 3.1vw, 62px);
    --display: Bahnschrift, "DIN Alternate", "Segoe UI", system-ui, sans-serif;
    --mono: "Cascadia Mono", Consolas, "DejaVu Sans Mono", monospace;
    --glyph: "Segoe UI Symbol", "Noto Sans Symbols2", "DejaVu Sans", sans-serif;
  }
  * { box-sizing: border-box; }
  body { margin: 0; background: var(--bg); color: var(--text); font: 15px/1.45 "Segoe UI", system-ui, sans-serif; }
  small { color: var(--dim); }
  b { font-weight: 600; }

  /* ---- top bar */
  header { display: flex; align-items: center; gap: 14px; padding: 10px 16px; border-bottom: 1px solid var(--line); background: #0c131a; }
  h1 { font: 700 24px/1 var(--display); letter-spacing: 0.5px; margin: 0; white-space: nowrap; }
  h1 i { display: inline-block; width: 11px; height: 11px; border-radius: 50%; background: var(--green); box-shadow: 0 0 10px var(--green); margin-right: 9px; vertical-align: 2px; }
  .chip { font: 600 13px/1 var(--display); padding: 6px 10px; border-radius: 20px; border: 1px solid var(--line); color: var(--dim); white-space: nowrap; }
  .chip.real { color: var(--green); border-color: var(--green2); }
  .chip.keys { color: #10130a; background: var(--yellow); border-color: var(--yellow); }
  #status { flex: 1; min-width: 0; font-size: 16px; font-weight: 600; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  #status.busy { color: var(--yellow); } #status.bad { color: #ff7b80; }
  #stop { font: 700 19px/1 var(--display); letter-spacing: 1px; color: #fff; background: var(--red); border: 0; border-radius: 8px; padding: 13px 30px; cursor: pointer;
          box-shadow: 0 0 0 1px #ff8a8f inset, 0 4px 18px rgba(229, 56, 59, 0.35); }
  #stop:hover { background: #f04a4d; } #stop:active { transform: translateY(1px); }

  /* ---- the three columns: what the camera sees, what the robot believes, what happens now */
  main { display: grid; grid-template-columns: minmax(0, 1fr) auto clamp(320px, 20vw, 400px); gap: 14px; padding: 14px 16px; align-items: start; }
  body.nocam main { grid-template-columns: auto minmax(330px, 520px); justify-content: center; }
  body.nocam #leftcol { display: none; }
  #leftcol { display: grid; gap: 14px; min-width: 0; }
  #simframe { position: relative; background: #000; line-height: 0; min-height: 120px; }
  #simpic { width: 100%; display: block; }
  #simhud { left: 10px; top: 10px; } #simhud i { display: inline-block; width: 8px; height: 8px; border-radius: 50%; background: var(--green); margin-right: 6px; }
  #simswitch { margin-left: auto; font: 400 13px/1 "Segoe UI", system-ui, sans-serif; cursor: pointer; }
  #simnote { line-height: 1.4; padding: 14px; color: var(--yellow); }
  #simwrap.off #simframe { display: none; }
  @media (max-width: 1150px) { main { grid-template-columns: 1fr; } #boardcol { justify-self: center; } }
  .panel { background: var(--panel); border: 1px solid var(--line); border-radius: 12px; }
  .panel > h2 { font: 600 17px/1 var(--display); letter-spacing: 0.3px; margin: 0; padding: 12px 14px 10px; display: flex; align-items: baseline; gap: 10px; }
  .panel > h2 small { font: 400 13px/1.2 "Segoe UI", system-ui, sans-serif; }

  /* ---- camera */
  #camframe { position: relative; background: #000; line-height: 0; min-height: 220px; }
  #cam { width: 100%; display: block; cursor: pointer; min-height: 220px; }
  #freeze, #grid { position: absolute; left: 0; top: 0; width: 100%; height: 100%; }
  #grid { pointer-events: none; } #grid.marking { pointer-events: auto; cursor: crosshair; }
  .hud { position: absolute; pointer-events: none; font: 600 13px/1.2 var(--display); color: var(--green); background: rgba(8, 14, 20, 0.72);
         border: 1px solid rgba(61, 255, 143, 0.45); border-radius: 6px; padding: 6px 9px; }
  #hudlive { left: 10px; top: 10px; } #hudlive i { display: inline-block; width: 8px; height: 8px; border-radius: 50%; background: var(--red); margin-right: 6px; animation: blink 1.6s steps(2) infinite; }
  #hudinfo { right: 10px; top: 10px; text-align: right; white-space: pre-line; }
  #hudnote { left: 10px; bottom: 10px; font-size: 15px; } #hudnote.wait { color: var(--yellow); border-color: rgba(255, 214, 10, 0.55); }
  #camask { text-align: center; font: 600 16px/1.35 var(--display); color: #10130a; background: var(--yellow); padding: 9px 14px; }   /* above the picture, so that it never hides a corner */
  #camask.ok { background: var(--green); }
  #cambar { display: flex; flex-wrap: wrap; align-items: center; gap: 6px 16px; padding: 10px 14px; font-size: 14px; }
  #cambar label { cursor: pointer; white-space: nowrap; } #cambar small { flex: 1 1 220px; }
  @keyframes blink { 50% { opacity: 0.25; } }

  /* ---- the board as the robot believes it stands */
  #boardcol { padding-bottom: 10px; width: min-content; }     /* as wide as the board: the words under it wrap, and do not widen it */
  #boardwrap { margin: 0 14px; padding: 7px 9px 3px 3px; border-radius: 6px; background: linear-gradient(160deg, var(--ply), var(--ply2)); box-shadow: 0 10px 30px rgba(0, 0, 0, 0.45); }
  table.board { border-collapse: collapse; }
  table.board td.sq { width: var(--sq); height: var(--sq); padding: 0; text-align: center; vertical-align: middle; cursor: pointer; user-select: none;
                      font: calc(var(--sq) * 0.74)/1 var(--glyph); }
  td.light { background: var(--ply); } td.dark { background: var(--graphite); }
  td.lab { width: 20px; height: 20px; text-align: center; color: #3a2a12; font: 600 13px/1 var(--display); }
  .white { color: #fdfdfd; text-shadow: 1px 0 0 #111, -1px 0 0 #111, 0 1px 0 #111, 0 -1px 0 #111, 0 3px 5px rgba(0, 0, 0, 0.55); }
  .black { color: #0d0f11; text-shadow: 1px 0 0 rgba(255, 255, 255, 0.55), -1px 0 0 rgba(255, 255, 255, 0.55), 0 1px 0 rgba(255, 255, 255, 0.55), 0 -1px 0 rgba(255, 255, 255, 0.55); }
  td.sel { background: var(--yellow) !important; }
  td.last { box-shadow: inset 0 0 0 3px var(--green), inset 0 0 16px rgba(61, 255, 143, 0.65); }
  td.calsel { box-shadow: inset 0 0 0 4px var(--cyan); } td.calnow { box-shadow: inset 0 0 0 5px var(--red); }
  td.fixed { background-image: linear-gradient(225deg, var(--green2) 0, var(--green2) 9px, transparent 9px); }
  td.lab.pick { cursor: pointer; color: #0b4f8a; font-weight: 700; text-decoration: underline; }
  .side { text-align: center; color: var(--dim); font-size: 13px; padding: 6px 4px; }

  /* ---- the right column */
  #signal { font: 700 26px/1.15 var(--display); letter-spacing: 0.4px; text-align: center; padding: 18px 12px; border-radius: 12px; margin-bottom: 12px; border: 1px solid var(--line); }
  #signal.idle { color: var(--dim); background: var(--panel); font-weight: 600; font-size: 20px; }
  #signal.go { color: #04130a; background: var(--green); border-color: var(--green); box-shadow: 0 0 34px rgba(61, 255, 143, 0.45); animation: go 0.7s ease-out 2; }
  #signal.wait { color: #ff9a9e; background: #33161a; border-color: var(--red); }
  #signal.ask { color: #10130a; background: var(--yellow); border-color: var(--yellow); }
  @keyframes go { 0% { box-shadow: 0 0 0 0 rgba(61, 255, 143, 0.9); } 100% { box-shadow: 0 0 0 22px rgba(61, 255, 143, 0); } }
  #tabs { display: flex; border-bottom: 1px solid var(--line); padding: 0 6px; }
  .tab { font: 600 15px/1 var(--display); color: var(--dim); background: none; border: 0; border-bottom: 3px solid transparent; padding: 13px 12px 10px; margin: 0; cursor: pointer; border-radius: 0; }
  .tab:hover { color: var(--text); background: none; } .tab.on { color: var(--green); border-bottom-color: var(--green); }
  .pane { padding: 12px 14px 14px; } .pane > div { margin: 8px 0; }

  button { font: 600 14px/1 "Segoe UI", system-ui, sans-serif; color: var(--text); background: var(--panel2); border: 1px solid var(--line); border-radius: 7px; padding: 9px 13px; margin: 2px; cursor: pointer; }
  button:hover { background: #26384a; border-color: #3d566f; }
  button.go { color: #04130a; background: var(--green); border-color: var(--green); } button.go:hover { background: #6bffab; }
  button.bad { color: #ffb3b6; border-color: #7a2b30; background: #33161a; }
  button:focus-visible, input:focus-visible, select:focus-visible, .tab:focus-visible { outline: 2px solid var(--cyan); outline-offset: 2px; }
  input[type=text], input[type=number], select { font: 15px/1.2 "Segoe UI", system-ui, sans-serif; color: var(--text); background: #0c131a; border: 1px solid var(--line); border-radius: 7px; padding: 8px 9px; }
  input[type=text] { width: 100%; } input[type=text]:disabled { opacity: 0.45; }
  input[type=checkbox], input[type=radio], input[type=range] { accent-color: var(--green); }
  .line { display: flex; gap: 6px; align-items: center; } .line input[type=text] { flex: 1; min-width: 0; }
  kbd { font: 12px/1 var(--mono); background: #0c131a; border: 1px solid var(--line); border-radius: 4px; padding: 2px 6px; color: var(--text); }
  .logbox { font: 12.5px/1.5 var(--mono); color: #b9c8d4; white-space: pre-wrap; overflow-y: auto; background: #0c131a; border: 1px solid var(--line); border-radius: 8px; padding: 8px 10px; }
  .logbox:empty { display: none; }

  #gamenew { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; }
  .pick { width: 100%; display: flex; align-items: center; gap: 10px; } .pick > span { width: 74px; flex: none; font-size: 13.5px; opacity: 0.85; }
  .seg { display: flex; flex: 1; border: 1px solid var(--line); border-radius: 9px; overflow: hidden; background: var(--panel2); }
  .seg button { flex: 1; margin: 0; padding: 9px 4px; border: 0; border-radius: 0; background: transparent; color: var(--text); font: 600 13.5px/1 var(--display); cursor: pointer; }
  .seg button + button { border-left: 1px solid var(--line); }
  .seg button:hover { background: #22364a; }
  .seg button.on { background: #173527; color: var(--green); box-shadow: inset 0 0 0 1px var(--green); }
  #boardbar { display: flex; align-items: center; gap: 10px; padding: 10px 14px 12px; } #boardbar small { font-size: 12.5px; line-height: 1.35; opacity: 0.8; } #boardbar button { white-space: nowrap; }
  #prompt { padding: 12px; border-radius: 10px; background: var(--panel2); border: 1px solid var(--line); border-left: 4px solid var(--cyan); font-size: 16px; font-weight: 600; }
  #prompt.need { border-left-color: var(--yellow); }
  #prompt button { margin-top: 10px; font-size: 15px; }
  #camnote { margin-top: 6px; font-weight: 400; font-size: 14px; color: var(--green); min-height: 18px; } #camnote.wait { color: var(--yellow); }
  #tray, #lost { font-weight: 400; font-size: 13px; color: var(--dim); }
  #tray span.tp { display: inline-block; width: 32px; height: 32px; line-height: 32px; text-align: center; font: 24px/32px var(--glyph); background: var(--graphite); margin: 2px; border-radius: 5px; cursor: pointer; }
  #tray span.tp.sel { background: var(--yellow); }
  #lost span { font: 22px/1.3 var(--glyph); letter-spacing: 1px; margin-left: 6px; } #lost span.black { background: var(--ply); border-radius: 4px; padding: 0 4px; }
  #moves { max-height: 230px; } #callines { max-height: 150px; } #log { max-height: 190px; } #pilog { max-height: 150px; }
  .pad { display: flex; flex-wrap: wrap; align-items: center; gap: 8px 16px; margin-top: 10px; font-weight: 400; font-size: 14px; }
  .padgrid { display: grid; grid-template-columns: repeat(3, 46px) 12px 64px; grid-template-rows: 42px 42px; gap: 4px; }
  .padgrid button { margin: 0; padding: 0; font-size: 18px; } .padgrid button.h { font-size: 13px; }
  .pad .steps button { margin: 0 2px 0 0; padding: 6px 9px; } .pad .steps button.on { color: #04130a; background: var(--green); border-color: var(--green); }
  .pad select { padding: 5px 6px; font-size: 13px; max-width: 100%; } .pad .upis { display: block; margin-top: 4px; }
  .keys { padding: 10px; border-radius: 10px; background: var(--panel2); border: 1px solid var(--line); } .keys.on { border-color: var(--yellow); }
  #calsetup .step { margin: 0 0 16px; }
  h3 { font: 600 16px/1.2 var(--display); margin: 0 0 8px; display: flex; align-items: center; gap: 8px; }
  h3 i { font-style: normal; width: 24px; height: 24px; border-radius: 50%; background: var(--green); color: #04130a; display: inline-flex; align-items: center; justify-content: center; font-size: 14px; }
  .tiles { display: grid; gap: 6px; } .tiles.three { grid-template-columns: repeat(3, 1fr); } .tiles.two { grid-template-columns: 1fr 1fr; }
  .tile { display: block; text-align: left; margin: 0 0 6px; padding: 10px 11px; border-radius: 9px; background: var(--panel2); border: 1px solid var(--line); cursor: pointer; color: var(--text); }
  .tiles .tile { margin: 0; } button.tile { text-align: center; }
  .tile b { display: block; font-size: 15px; } .tile small { display: block; font-size: 12.5px; line-height: 1.35; margin-top: 2px; }
  .tile:hover { border-color: #3d566f; }
  .tile.on, .opt:has(input:checked) { border-color: var(--green); background: #173527; box-shadow: inset 0 0 0 1px var(--green); }
  .opt { position: relative; } .opt input[type=radio] { position: absolute; opacity: 0; pointer-events: none; }
  .opt:has(input:focus-visible) { outline: 2px solid var(--cyan); outline-offset: 2px; }
  .opt select { margin-top: 6px; padding: 5px 6px; font-size: 13px; max-width: 100%; }
  .hint { color: var(--dim); font-size: 13px; line-height: 1.4; margin: 8px 0; }
  .chosen { display: flex; align-items: center; justify-content: space-between; padding: 6px 6px 6px 11px; border-radius: 9px; border: 1px dashed var(--line); font-size: 14px; }
  .chosen b { color: var(--green); font-size: 17px; } .chosen button { margin: 0; padding: 6px 10px; }
  .startrow { display: flex; gap: 8px; } .startrow button { margin: 0; } button.big { flex: 1; font-size: 16px; padding: 13px; }
  button:disabled { opacity: 0.45; cursor: default; }
  #calhead { display: flex; align-items: baseline; gap: 10px; } #calsq { font: 700 30px/1 var(--display); color: var(--yellow); } #calstep { font-size: 13px; color: var(--dim); font-weight: 400; }
  .bar { height: 5px; border-radius: 3px; background: #0c131a; margin: 8px 0 10px; overflow: hidden; } .bar i { display: block; height: 100%; width: 0; background: var(--green); transition: width 0.3s; }
  #caltext { white-space: pre-line; }
  #calhnote { font-weight: 400; font-size: 12.5px; line-height: 1.4; margin-top: 8px; opacity: 0.85; }
  #calprompt { padding: 12px; border-radius: 10px; background: var(--panel2); border: 1px solid var(--line); border-left: 4px solid var(--yellow); font-size: 15px; font-weight: 600; }
  #calprompt.wait { border-left-color: var(--cyan); } #calprompt button { margin-top: 10px; }
  #pisliders .sl { display: flex; align-items: center; gap: 8px; margin: 4px 0; }
  #pisliders .sl span { width: 70px; } #pisliders .sl input[type=range] { flex: 1; } #pisliders .sl input[type=number] { width: 68px; padding: 4px 6px; }
  #pipos { font: 13px/1.5 var(--mono); color: #b9c8d4; }
  #pidets span { display: inline-block; margin: 2px 4px 2px 0; padding: 3px 9px; border-radius: 12px; background: var(--panel2); border: 1px solid var(--line); font-size: 13px; }
 
  @media (prefers-reduced-motion: reduce) { #signal.go, #hudlive i { animation: none; } }
</style></head><body>
<header>
  <h1><i></i>Chess arm</h1>
  <span class="chip" id="mode"></span>
  <span class="chip keys" id="keychip" style="display: none">Keyboard control is on</span>
  <div id="status">starting...</div>
  <button id="stop">STOP</button>
</header>
<main>
  <div id="leftcol">
  <section class="panel" id="camwrap">
    <h2>What the robot sees <small>live camera, with the board it believes in drawn over it</small></h2>
    <div id="camask" style="display: none"><span id="cornerstext"></span></div>
    <div id="camframe"><img id="cam" alt="camera"><canvas id="freeze" style="display: none"></canvas><canvas id="grid"></canvas>
      <div class="hud" id="hudlive"><i></i>Live</div>
      <div class="hud" id="hudinfo"></div>
      <div class="hud" id="hudnote" style="display: none"></div>
    </div>
    <div id="cambar">
      <label><input type="checkbox" id="gridon" checked> Green boxes</label>
      <label><input type="checkbox" id="nameson"> Square names</label>
      <button id="cornersbtn" onclick="cornersStart()">Mark the board's corners</button>
      <small>If the boxes do not sit on the squares (the camera or the board was moved), mark the corners again. Click the picture to reconnect the video.</small>
    </div>
  </section>
  <section class="panel" id="simwrap">
    <h2>What the simulator does <small>every move is made here first, then by the real arm</small>
      <label id="simswitch"><input type="checkbox" id="simon" checked> Show</label></h2>
    <div id="simframe"><img id="simpic" alt="simulator">
      <div class="hud" id="simhud"><i></i>Simulator</div>
      <div id="simnote" style="display: none"><span id="simwhy"></span> <button onclick="simRetry()">Try again</button></div>
    </div>
  </section>
  </div>

  <section class="panel" id="boardcol">
    <h2>What the robot believes</h2>
    <div class="side" id="sidearm">arm's side</div>
    <div id="boardwrap"><table class="board" id="board"></table></div>
    <div class="side" id="sideyou">your side (the board as you see it sitting opposite the arm)</div>
    <div id="boardbar"><button onclick="send('reset')">Reset board</button>
      <small>Puts every piece on this board back on its start square. Set the real pieces up by hand.</small></div>
  </section>

  <section id="rightcol">
    <div id="signal" class="idle">Ready</div>
    <div class="panel">
      <div id="tabs">
        <button class="tab on" data-tab="game" onclick="showTab('game')">Game</button>
        <button class="tab" data-tab="manual" onclick="showTab('manual')">Manual</button>
        <button class="tab" data-tab="cal" onclick="showTab('cal')">Calibrate</button>
        <button class="tab" data-tab="arm" id="tab_arm" onclick="showTab('arm')" style="display: none" title="Sliders for every joint and lines straight to the Arduino">Arm</button>
      </div>

      <div class="pane" id="pane_game">
        <div id="game">
          <div id="gamebar">
            <div id="gamenew">
              <div class="pick"><span>Level</span>
                <div class="seg" id="seg_level"><button data-v="1">Beginner</button><button data-v="2">Easy</button><button data-v="3" class="on">Medium</button><button data-v="4">Hard</button></div></div>
              <div class="pick"><span>Arm plays</span>
                <div class="seg" id="seg_armside" title="Auto: the camera looks which colour stands on the arm's side"><button data-v="auto" class="on">Auto</button><button data-v="white">White</button><button data-v="black">Black</button></div></div>
              <button class="go" onclick="gameStart(false)">New game</button>
              <button onclick="gameStart(true)" title="Both sides are moved by hand; the camera reads every move and shows it here">Camera test (both sides by hand)</button>
            </div>
            <button id="gamestop" class="bad" onclick="post('/game/stop')" style="display: none">Stop game</button>
          </div>
          <div id="prompt" style="display: none"><span id="prompttext"></span>
            <div id="camnote"></div>
            <div><button id="gameok" class="go" onclick="answer('')">OK</button>
              <button id="gamewrong" class="bad" onclick="answer('wrong')" style="display: none">Wrong - take it back</button>
              <button id="gameedit" onclick="answer('edit')" style="display: none">Edit board</button>
              <span id="editbar" style="display: none">
                <button onclick="editRemove()">Remove the clicked piece</button>
                <button class="go" onclick="answer('done:w')">Done - WHITE to move</button>
                <button class="go" onclick="answer('done:b')">Done - BLACK to move</button></span></div>
            <div id="tray" style="display: none"></div></div>
          <div id="lost" style="display: none"></div>
          <div id="moves" class="logbox"></div>
        </div>
      </div>

      <div class="pane" id="pane_manual" style="display: none">
        <div class="line"><input type="text" id="cmd" placeholder="point e5     e5 c5     rest     take e2" autocomplete="off">
          <button onclick="submitCmd()">Send</button></div>
        <div><button onclick="send('rest')">Rest</button><button onclick="send('open')">Open grip</button><button onclick="send('close')">Close grip</button></div>
        <div class="keys" id="keysbox"><b>Move the hand in steps</b>
          <div class="pad"></div>
          <label style="display: block; margin-top: 8px"><input type="checkbox" id="keys"> the keyboard does the same</label>
          <small>Every press is one step: <kbd>&uarr;</kbd> <kbd>&darr;</kbd> <kbd>&larr;</kbd> <kbd>&rarr;</kbd> the same way as the buttons,
          <kbd>U</kbd> <kbd>D</kbd> up / down, <kbd>O</kbd> <kbd>C</kbd> open / close the grip. Hold a key to keep stepping. <kbd>Shift</kbd> + key = a small step.</small></div>
        <small>Or click a piece on the board, then the square it should go to.</small>
        <div id="log" class="logbox"></div>
      </div>

      <div class="pane" id="pane_cal" style="display: none">
        <div id="calbox">
          <div id="calintro"><button id="calopen" class="go" onclick="calOpen()">Calibrate again</button>
            <button id="calstop" class="bad" onclick="calAnswer('stop')" style="display: none">Stop calibration</button>
            <small id="calwhat" style="display: block; margin-top: 8px">Teach the arm where the squares really are. It goes to each square you choose;
              if the hand is right you press Save, if not you move it there first.</small></div>
          <div id="calsetup" style="display: none">
            <div class="step"><h3><i>1</i>Which squares?</h3>
              <div class="tiles three">
                <button class="tile" data-n="5" onclick="calPreset(5)"><b>Quick</b><small>5 squares</small></button>
                <button class="tile" data-n="12" onclick="calPreset(12)"><b>Good</b><small>12 squares</small></button>
                <button class="tile" data-n="21" onclick="calPreset(21)"><b>Best</b><small>21 squares</small></button>
                <button class="tile" data-n="16" onclick="calPreset(16)" style="grid-column: 1 / -1"><b>Far two rows</b><small>16 squares - where the stretched arm is least exact</small></button>
              </div>
              <div class="hint">Or click squares on the board yourself. A letter or number beside the board takes its whole column or row.</div>
              <div class="chosen"><span><b id="calcount">0</b> squares chosen</span><button onclick="calSel = {}; calPick = null; mark()">Clear</button></div>
            </div>
            <div class="step"><h3><i>2</i>What stands on them?</h3>
              <label class="tile opt"><input type="radio" name="calmode" value="auto" checked><b>The same as on this page's board</b>
                <small>Where a piece stands the arm grabs it; where the square is empty it points at the middle.</small></label>
              <label class="tile opt"><input type="radio" name="calmode" value="point"><b>Nothing - they are all empty</b>
                <small>The closed jaws point at the middle of each square.</small></label>
              <label class="tile opt"><input type="radio" name="calmode" value="pick"><b>A piece on every one</b>
                <small>The open jaws go round the piece.</small><select id="calkind" title="which piece stands there"></select></label>
            </div>
            <div class="step"><h3><i>3</i>Squares taught before</h3>
              <div class="tiles two">
                <label class="tile opt"><input type="radio" name="calold" value="keep" checked><b>Keep them</b><small>The new ones are added.</small></label>
                <label class="tile opt"><input type="radio" name="calold" value="forget"><b>Start fresh</b><small>The old ones are forgotten.</small></label>
              </div>
              <div class="hint">A square taught before has a green corner on the board.</div>
            </div>
            <div class="startrow"><button class="go big" id="calgo" onclick="calStart()">Start</button><button onclick="calClose()">Cancel</button></div>
          </div>
          <div id="calprompt" style="display: none">
            <div id="calhead"><span id="calsq"></span><span id="calstep"></span></div>
            <div class="bar"><i id="calbar"></i></div>
            <span id="caltext"></span>
            <div><button id="calsave" class="go" onclick="calAnswer('save')">Save</button>
              <button id="calsaveh" onclick="calAnswer('saveh')">Save + height</button>
              <button id="caltry" onclick="calAnswer('try')">Try the grip (close, lift, put down)</button>
              <button id="calnext" onclick="calAnswer('next')">Skip this square</button></div>
            <small id="calhnote" style="display: none">Save + height: first press Down until the closed jaws just touch the board, then press it.
              It also saves how high the hand is - far out the stretched arm hangs lower.</small>
            <div class="pad" id="calpad"></div></div>
          <div id="callines" class="logbox"></div>
        </div>
      </div>

      <div class="pane" id="pane_arm" style="display: none">
        <div id="pibox">
          <div><button onclick="pi('home')">home</button><button onclick="pi('open')">open</button><button onclick="pi('close')">close</button>
            <button onclick="pi('yes')">yes</button><button onclick="pi('no')">no</button><button onclick="pi('b 90 s 100 u 40 e 60 w 95 g 85')">all up</button></div>
          <div class="line"><input type="text" id="picmd" placeholder="straight to the arm:   g 60     b 90 s 120     speed 40" autocomplete="off">
            <button onclick="piSubmit()">Send</button></div>
          <small>These go straight to the Arduino, past the chess program. The next board command first reads where the arm is.</small>
          <div id="pisliders"></div>
          <div id="pipos"></div>
          <div><b>Objects the camera recognises</b> <small id="pinote"></small><div id="pidets"></div></div>
          <div><b>Arm's own log</b><div id="pilog" class="logbox"></div></div>
        </div>
      </div>
    </div>
  </section>
</main>
<script>
var selected = null, busy = false, held = null, alive = null;
var files = "abcdefgh", ranks = "87654321";
var boardEl = document.getElementById("board"), statusEl = document.getElementById("status");
var cmdEl = document.getElementById("cmd"), keysEl = document.getElementById("keys");
var GLYPH = {K: "♚", Q: "♛", R: "♜", B: "♝", N: "♞", P: "♟"}, TEXT = "︎";   // TEXT keeps the pawn from turning into an emoji
function glyph(sym) { return (GLYPH[sym] || sym) + TEXT; }
function keep(name, value) {                         // small choices of the page, remembered in this browser
  try { if (value === undefined) { return window.localStorage.getItem("arm_" + name); } window.localStorage.setItem("arm_" + name, value); } catch (e) {}
  return null;
}

function post(path, data) {
  return fetch(path, {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(data || {})})
    .then(function (r) { return r.json(); }).catch(function () { return {ok: false}; });
}

// ---- the four tabs of the right column
var tab = "game";
function showTab(name) {
  tab = name;
  var tabs = document.querySelectorAll(".tab"), panes = document.querySelectorAll(".pane");
  for (var i = 0; i < tabs.length; i++) { tabs[i].classList.toggle("on", tabs[i].getAttribute("data-tab") === name); }
  for (var j = 0; j < panes.length; j++) { panes[j].style.display = panes[j].id === "pane_" + name ? "" : "none"; }
  if (name === "arm") { piRefresh(); }
}

var game = {on: false}, sound = null;
function beep() {                                  // a short tone when it is time to move
  try {
    sound = sound || new (window.AudioContext || window.webkitAudioContext)();
    var o = sound.createOscillator(), v = sound.createGain();
    o.frequency.value = 880; v.gain.value = 0.08; o.connect(v); v.connect(sound.destination);
    o.start(); o.stop(sound.currentTime + 0.12);
  } catch (e) {}
}
function answer(text) { post("/game/answer", {text: text}).then(function (r) { if (!r.ok && r.why) { statusEl.textContent = r.why; } }); }
// the choices beside New game: one of a row of buttons, remembered in this browser
function segValue(id) { var b = document.querySelector("#seg_" + id + " button.on"); return b ? b.getAttribute("data-v") : ""; }
function segPick(id, v) {
  var bs = document.querySelectorAll("#seg_" + id + " button"), hit = false;
  for (var i = 0; i < bs.length; i++) { if (bs[i].getAttribute("data-v") === v) { hit = true; } }
  if (!hit) { return; }
  for (var j = 0; j < bs.length; j++) { bs[j].classList.toggle("on", bs[j].getAttribute("data-v") === v); }
}
["level", "armside"].forEach(function (id) {
  segPick(id, keep("seg_" + id) || "");
  document.getElementById("seg_" + id).addEventListener("click", function (e) {
    var v = e.target.getAttribute && e.target.getAttribute("data-v");
    if (v) { segPick(id, v); keep("seg_" + id, v); }
  });
});
function gameStart(hands) {
  post("/game/start", {level: parseInt(segValue("level"), 10) || 3, hands: hands, side: segValue("armside") || "auto"}).then(function (r) { if (!r.ok && r.why) { statusEl.textContent = r.why; statusEl.className = "bad"; } });
}
// the big sign: GO when a move can be made, WAIT while the arm or the camera is busy
function setSignal(kind, text) {
  var sg = document.getElementById("signal");
  if (sg.className === kind && sg.textContent === text) { return; }
  if (kind === "go" && sg.className !== "go" && game.on) { beep(); }
  if (kind === "ask" && sg.className !== "ask" && game.on) { showTab("game"); }
  sg.className = kind; sg.textContent = text;
}
function showSignal() {
  var g = game, c = cal;
  if (c.on) {
    if (c.phase === "adjust") { setSignal("go", "YOUR TURN - set the hand right on " + c.sq); } else { setSignal("wait", "WAIT - the arm is moving"); }
  } else if (g.on) {
    if (g.need === "move") {
      if (g.ready) { setSignal("go", "GO - " + (g.side === "YOUR" ? "your move" : g.side + " to move")); }
      else { setSignal("wait", "WAIT - the camera is catching up"); }
    } else if (!g.need) { setSignal("wait", "WAIT" + (g.hands ? "" : " - the arm is moving")); }
    else { setSignal("ask", "LOOK BELOW - the page needs you"); }
  } else { setSignal("idle", "Ready - no game is running"); }
}
function showGame(g) {
  var was = game; game = g;
  if (g.on && !was.on) { showTab("game"); }
  document.getElementById("gamenew").style.display = g.on ? "none" : "";
  document.getElementById("gamestop").style.display = g.on ? "" : "none";
  var box = document.getElementById("prompt");
  box.style.display = g.on ? "" : "none";
  box.className = g.need ? "need" : "";
  document.getElementById("prompttext").textContent = g.prompt || "";
  var cn = document.getElementById("camnote"), hn = document.getElementById("hudnote"), waiting = /waiting|catching|looking/.test(g.note || "");
  cn.textContent = g.note ? "camera: " + g.note : "";
  cn.className = waiting ? "wait" : "";
  hn.style.display = g.note ? "" : "none"; hn.textContent = g.note || ""; hn.className = "hud" + (waiting ? " wait" : "");
  var ok = document.getElementById("gameok");
  ok.style.display = (g.need === "ok" || g.need === "confirm" || (g.need === "move" && g.camera)) ? "" : "none";
  ok.textContent = g.need === "confirm" ? "Yes" : (g.need === "move" ? "Read the board now" : "OK");
  var turn = g.need === "move" || g.need === "fix";
  document.getElementById("gamewrong").style.display = (g.undo && turn) ? "" : "none";
  document.getElementById("gamewrong").textContent = g.need === "fix" ? "Take one more back" : "Wrong - take it back";
  document.getElementById("gameedit").style.display = (g.hands && turn) ? "" : "none";
  document.getElementById("editbar").style.display = g.need === "edit" ? "" : "none";
  var tray = document.getElementById("tray"), key = JSON.stringify(g.tray) + "|" + selected;
  tray.style.display = g.need === "edit" ? "" : "none";
  if (tray.getAttribute("data-key") !== key) {
    tray.setAttribute("data-key", key);
    var h = g.tray.length ? "off the board: " : "off the board: nothing";
    for (var j = 0; j < g.tray.length; j++) {
      var p = g.tray[j];
      h += "<span class='tp " + (p.white ? "white" : "black") + (selected === "t:" + p.name ? " sel" : "") + "' data-name='" + p.name + "'>" + glyph(p.sym) + "</span>";
    }
    tray.innerHTML = h;
  }
  if (was.need !== g.need) { selected = null; mark(); }
  var m = document.getElementById("moves"), text = g.lines.join("\n");
  if (m.textContent !== text) { m.textContent = text; m.scrollTop = m.scrollHeight; }
  cmdEl.placeholder = g.on ? "your move, like e2e4 (or click it on the board)" : "point e5     e5 c5     rest     take e2";
  var cells = boardEl.querySelectorAll("td.sq");
  for (var i = 0; i < cells.length; i++) { cells[i].classList.toggle("last", g.last.indexOf(cells[i].getAttribute("data-sq")) >= 0); }
  if (was.on !== g.on) { selected = null; mark(); }
  if ((was.last || []).join() !== g.last.join() || was.on !== g.on) { drawGrid(); }
  scanKick();
}
// the pieces that have left the board since the game began, counted from the board itself
var START = {K: 1, Q: 1, R: 2, B: 2, N: 2, P: 8};
function showLost(board) {
  var el = document.getElementById("lost"), on = game.on && game.need !== "edit";
  el.style.display = on ? "" : "none";
  if (!on) { return; }
  var n = {w: {}, b: {}}, out = {w: "", b: ""};
  for (var q in board) { var c = board[q][1] ? "w" : "b"; n[c][board[q][0]] = (n[c][board[q][0]] || 0) + 1; }
  ["w", "b"].forEach(function (c) {
    "QRBNP".split("").forEach(function (k) { for (var i = (n[c][k] || 0); i < START[k]; i++) { out[c] += glyph(k); } });
  });
  var html = "white pieces taken:" + (out.w ? "<span class='white'>" + out.w + "</span>" : " none")
    + "<br>black pieces taken:" + (out.b ? "<span class='black'>" + out.b + "</span>" : " none");
  if (el.getAttribute("data-key") !== html) { el.setAttribute("data-key", html); el.innerHTML = html; }
}
function editRemove() { if (selected && selected.indexOf("t:") !== 0) { answer("rm:" + selected); } selected = null; mark(); }
document.getElementById("tray").addEventListener("click", function (e) {
  var name = e.target.getAttribute && e.target.getAttribute("data-name");
  if (name) { selected = (selected === "t:" + name) ? null : "t:" + name; mark(); }
});
function send(text) { post("/cmd", {cmd: text}).then(function (r) { if (!r.ok && r.why) { statusEl.textContent = r.why; } }); }
function submitCmd() {
  var t = cmdEl.value.trim();
  cmdEl.value = "";
  if (game.on) { answer(t); return; }             // in a game the box takes your move; Enter alone = OK / "I moved"
  if (t) { send(t); }
}
cmdEl.addEventListener("keydown", function (e) { if (e.key === "Enter") { submitCmd(); } });
document.getElementById("stop").addEventListener("click", function () { stopHold(); post("/stop"); });

var armWhite = null;
function armLow() { return stand !== "front"; }      // you stand behind the arm: its side is at the bottom of the page's board
function build(white) {                              // the board as you see it from where you stand
  armWhite = white;
  var whiteLow = white === armLow();                 // the colour on the bottom row of the page
  files = whiteLow ? "abcdefgh" : "hgfedcba"; ranks = whiteLow ? "87654321" : "12345678";
  var html = "";
  for (var r = 0; r < 8; r++) {
    html += "<tr><td class='lab' data-rank='" + ranks[r] + "'>" + ranks[r] + "</td>";
    for (var f = 0; f < 8; f++) {
      var sq = files[f] + ranks[r], dark = ("abcdefgh".indexOf(files[f]) + parseInt(ranks[r], 10)) % 2 === 1;    // a1 is dark, h1 is light
      html += "<td class='sq " + (dark ? "dark" : "light") + "' id='sq_" + sq + "' data-sq='" + sq + "'></td>";
    }
    html += "</tr>";
  }
  html += "<tr><td class='lab'></td>";
  for (var k = 0; k < 8; k++) { html += "<td class='lab' data-file='" + files[k] + "'>" + files[k] + "</td>"; }
  boardEl.innerHTML = html + "</tr>";
  var armText = "arm's side (" + (white ? "white" : "black") + ")", farText = "far side (" + (white ? "black" : "white") + ")";
  document.getElementById("sidearm").textContent = armLow() ? farText : armText;
  document.getElementById("sideyou").textContent = armLow() ? armText + " - you stand here, behind the arm"
                                                            : "your side (the board as you see it sitting opposite the arm)";
  mark();
}
boardEl.addEventListener("click", function (e) {
  var el = e.target, sq = el.getAttribute && el.getAttribute("data-sq");
  if (calSetup && !cal.on) {                                   // choosing the squares to calibrate
    var list = sq ? [sq] : [], fl = el.getAttribute && el.getAttribute("data-file"), rk = el.getAttribute && el.getAttribute("data-rank");
    for (var i = 0; i < 8 && (fl || rk); i++) { list.push(fl ? fl + "12345678"[i] : "abcdefgh"[i] + rk); }
    var all = list.length > 0 && list.every(function (q) { return calSel[q]; });
    list.forEach(function (q) { if (all) { delete calSel[q]; } else { calSel[q] = true; } });
    calPick = null; mark(); return;
  }
  if (!sq || busy || cal.on || (game.on && game.need !== "move" && game.need !== "confirm" && game.need !== "fix" && game.need !== "edit")) { return; }
  if (game.on && game.need === "edit") {                     // setting the board up by hand: any piece to any square
    if (selected === null) { if (el.textContent) { selected = sq; } }
    else {
      var from = selected; selected = null;
      if (from.indexOf("t:") === 0) { answer("put:" + from.slice(2) + ":" + sq); }
      else if (from !== sq) { answer("mv:" + from + ":" + sq); }
    }
    mark(); return;
  }
  if (selected === null) { if (el.textContent) { selected = sq; } }
  else { var a = selected; selected = null; if (a !== sq) { if (game.on) { answer(a + sq); } else { send(a + " " + sq); } } }
  mark();
});
function mark() {
  var cells = boardEl.querySelectorAll("td.sq"), fixed = cal.fixed || [], n = 0;
  for (var i = 0; i < cells.length; i++) {
    var q = cells[i].getAttribute("data-sq");
    cells[i].classList.toggle("sel", q === selected);
    cells[i].classList.toggle("calsel", !!(calSetup && !cal.on && calSel[q]) || (cal.on && (cal.squares || []).indexOf(q) >= 0 && q !== cal.sq));
    cells[i].classList.toggle("calnow", !!(cal.on && q === cal.sq));
    cells[i].classList.toggle("fixed", fixed.indexOf(q) >= 0);
  }
  for (var k in calSel) { if (calSel[k]) { n++; } }
  document.getElementById("calcount").textContent = n;
  var go = document.getElementById("calgo"), tiles = document.querySelectorAll("#calsetup button.tile");
  go.disabled = n === 0; go.textContent = n ? "Start with " + n + " square" + (n === 1 ? "" : "s") : "Choose squares first";
  for (var t = 0; t < tiles.length; t++) { tiles[t].classList.toggle("on", parseInt(tiles[t].getAttribute("data-n"), 10) === calPick); }
  var labs = boardEl.querySelectorAll("td.lab");
  for (var j = 0; j < labs.length; j++) { labs[j].classList.toggle("pick", calSetup && !cal.on); }
}

// ---- calibration of single squares
var cal = {on: false}, calSel = {}, calSetup = false, calKinds = "", calPick = null;
function calOpen() { calSetup = true; document.getElementById("calsetup").style.display = ""; document.getElementById("calintro").style.display = "none"; selected = null; mark(); }
function calClose() { calSetup = false; document.getElementById("calsetup").style.display = "none"; document.getElementById("calintro").style.display = ""; mark(); }
function calPreset(n) {                             // squares spread over the board; the four corners are already exact
  var sets = {5: [[0, 4], [7, 3], [3, 0], [4, 7], [3, 4]]}, list = sets[n] || [], ix = n === 12 ? [0, 2, 5, 7] : [0, 2, 4, 5, 7];
  if (n === 16) { for (var c = 0; c < 8; c++) { list.push([6, c]); list.push([7, c]); } }      // the two rows furthest from the arm
  else if (!sets[n]) {
    for (var a = 0; a < ix.length; a++) { for (var b = 0; b < ix.length; b++) {
      if (!((ix[a] === 0 || ix[a] === 7) && (ix[b] === 0 || ix[b] === 7))) { list.push([ix[a], ix[b]]); }
    } }
  }
  calSel = {}; calPick = n;
  var fs = armWhite ? "hgfedcba" : "abcdefgh", rs = armWhite ? "12345678" : "87654321";      // the same squares however the page's board is turned
  list.forEach(function (c) { calSel[fs[c[1]] + rs[c[0]]] = true; });            // row counted from the arm, column from the left seen from opposite it
  mark();
}
function calAnswer(a) { post("/cal/answer", {a: a}).then(function (r) { if (!r.ok && r.why) { statusEl.textContent = r.why; } }); }
function calStart() {
  var squares = [], mode = document.querySelector("input[name=calmode]:checked").value;
  for (var k in calSel) { if (calSel[k]) { squares.push(k); } }
  post("/cal/start", {squares: squares, mode: mode, kind: document.getElementById("calkind").value,
                      forget: document.querySelector("input[name=calold]:checked").value === "forget"}).then(function (r) {
    if (!r.ok) { statusEl.textContent = r.why || "could not start"; statusEl.className = "bad"; return; }
    calClose();
    if (!keysEl.checked) { keysEl.checked = true; keysEl.dispatchEvent(new Event("change")); }
    if (!gridEl.checked) { gridEl.checked = true; loadOverlay(); }
  });
}
function showCal(c, kinds) {
  var was = cal;
  cal = c;
  if (c.on && !was.on) { showTab("cal"); }
  if (kinds.join() !== calKinds) {
    calKinds = kinds.join();
    document.getElementById("calkind").innerHTML = "<option value='board'>the piece this page's board shows there</option>"
      + kinds.map(function (k) { return "<option value='" + k + "'>a " + k + " on every one</option>"; }).join("");
  }
  document.getElementById("calopen").style.display = (c.on || game.on) ? "none" : "";
  document.getElementById("calwhat").style.display = c.on ? "none" : "";
  document.getElementById("calstop").style.display = c.on ? "" : "none";
  var box = document.getElementById("calprompt");
  box.style.display = c.on ? "" : "none";
  box.className = c.phase === "adjust" ? "" : "wait";
  var adj = c.phase === "adjust", words = c.text || "";
  if (c.on && c.sq && adj) {
    words = c.saved
      ? "Saved. The arm went to rest and came back: this is where it really lands.\n\nRight? Press Save.\nNot right? Move it with the arrows, then press Save."
      : (c.mode === "pick" ? "A " + c.kind + " must stand on this square, between the open jaws." : "This square must be empty. The closed jaws point at its middle.")
        + "\n\nHand right? Press Save.\nNot right? Move it with the arrows, then press Save.";
  } else if (c.on && c.sq && c.text.indexOf("rest") < 0) { words = "The arm is going to " + c.sq + "..."; }
  document.getElementById("caltext").textContent = words;
  document.getElementById("calsq").textContent = c.on && c.sq ? c.sq : "";
  document.getElementById("calstep").textContent = c.on && c.sq ? "square " + (c.i + 1) + " of " + c.n : "";
  document.getElementById("calbar").style.width = (c.on && c.n ? Math.round(100 * c.i / c.n) : 0) + "%";
  document.getElementById("calsave").style.display = adj ? "" : "none";
  document.getElementById("calsaveh").style.display = (adj && c.mode === "point") ? "" : "none";
  document.getElementById("calhnote").style.display = (adj && c.mode === "point") ? "block" : "none";
  document.getElementById("calnext").style.display = adj ? "" : "none";
  document.getElementById("calpad").style.display = adj ? "" : "none";
  document.getElementById("calnext").textContent = c.saved ? "Next square" : "Skip this square";
  document.getElementById("caltry").style.display = (adj && c.mode === "pick") ? "" : "none";
  var m = document.getElementById("callines"), text = c.lines.join("\n");
  if (m.textContent !== text) { m.textContent = text; m.scrollTop = m.scrollHeight; }
  if (was.on !== c.on || was.sq !== c.sq || (was.fixed || []).join() !== c.fixed.join()) { mark(); drawGrid(); }
}

// ---- the arm directly: what the Pi's own page (port 8000) offered
var piBox = document.getElementById("pibox"), piCmd = document.getElementById("picmd");
function piSay(r) { if (!r.ok) { statusEl.textContent = r.why || "the arm did not take that"; statusEl.className = "bad"; } else if (r.why) { statusEl.textContent = r.why; } }
function pi(cmd) { post("/pi/cmd", {cmd: cmd}).then(piSay); }
function piSubmit() { var c = piCmd.value.trim(); piCmd.value = ""; if (c) { pi(c); } }
piCmd.addEventListener("keydown", function (e) { if (e.key === "Enter") { piSubmit(); } });
// the six sliders of the Pi's page: let go of one (or press Enter in its number box) and that joint goes there
var PI_JOINTS = [["base", "b", 0, 180], ["shoulder", "s", 40, 160], ["upper", "u", 15, 150], ["elbow", "e", 0, 180], ["wrist", "w", 0, 180], ["grip", "g", 45, 180]];
var piDrag = {};
(function () {
  var box = document.getElementById("pisliders");
  PI_JOINTS.forEach(function (j) {
    var row = document.createElement("div");
    row.className = "sl";
    row.innerHTML = "<span>" + j[0] + "</span><input type='range' min='" + j[2] + "' max='" + j[3] + "'><input type='number' min='" + j[2] + "' max='" + j[3] + "' step='1'>";
    box.appendChild(row);
    var s = row.querySelector("input[type=range]"), n = row.querySelector("input[type=number]");
    j.push(s, n);
    function go(v) {
      v = Math.max(j[2], Math.min(j[3], Math.round(Number(v))));
      if (isNaN(v)) { return; }
      s.value = v; n.value = v; piDrag[j[0]] = Date.now();
      pi(j[1] + " " + v);
    }
    s.addEventListener("input", function () { piDrag[j[0]] = Date.now(); n.value = s.value; });
    s.addEventListener("change", function () { go(s.value); });
    n.addEventListener("focus", function () { piDrag[j[0]] = Date.now() + 600000; });
    n.addEventListener("blur", function () { piDrag[j[0]] = Date.now(); });
    n.addEventListener("keydown", function (e) { e.stopPropagation(); if (e.key === "Enter") { go(n.value); n.blur(); } });
  });
})();
function piRefresh() {
  if (tab !== "arm" || document.hidden) { return; }
  fetch("/pi/state").then(function (r) { return r.json(); }).then(function (s) {
    if (!s.ok) { document.getElementById("pipos").textContent = s.why || "no answer"; return; }
    var p = s.pos || {}, names = ["base", "shoulder", "upper", "elbow", "wrist", "grip"];
    document.getElementById("pipos").textContent = (s.connected ? "" : "ARDUINO NOT CONNECTED   ") + names.map(function (n) { return n + " " + (p[n] === undefined ? "?" : p[n]); }).join("   ")
      + (s.busy ? "   - busy" + (s.action ? ": " + s.action : "") : "");
    PI_JOINTS.forEach(function (j) {                       // the sliders follow the arm, except the one being moved
      if (p[j[0]] !== undefined && Date.now() - (piDrag[j[0]] || 0) > 2500) { j[4].value = p[j[0]]; j[5].value = p[j[0]]; }
    });
    document.getElementById("pinote").textContent = s.note ? "(" + s.note + ")" : "";
    var h = "";
    (s.dets || []).forEach(function (d) {
      h += "<span>" + d.label + (d.conf ? " " + Math.round(d.conf * 100) + "%" : "") + "</span>";
    });
    document.getElementById("pidets").innerHTML = h || "<small>nothing</small>";
    var lg = document.getElementById("pilog"), text = (s.log || []).join("\n");
    if (lg.textContent !== text) { lg.textContent = text; lg.scrollTop = lg.scrollHeight; }
  }).catch(function () {});
}
setInterval(piRefresh, 1200);

// ---- what is drawn over the camera picture: a green box on every square, a brighter one where the robot believes a
// piece stands (with its name), the last move in yellow, and a line that sweeps the board while the camera watches.
// The boxes are placed from the board's four corners marked in the picture ("Mark the board's corners").
var gridEl = document.getElementById("gridon"), namesEl = document.getElementById("nameson"), gridCv = document.getElementById("grid"), freezeCv = document.getElementById("freeze");
var over = null, marking = null, lastBoard = {}, boardKey = "", scanTimer = null, noGrid = false;
var CORNERS = ["NEAR the arm, on the arm's LEFT", "NEAR the arm, on the arm's RIGHT", "FAR from the arm, on the arm's RIGHT", "FAR from the arm, on the arm's LEFT"];
var GREEN = "#3dff8f", YELLOW = "#ffd60a";
var calm = !!(window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches);
if (keep("grid") === "off") { gridEl.checked = false; }
if (keep("names") === "on") { namesEl.checked = true; }
function cornersSay(text, good) {
  document.getElementById("cornerstext").textContent = text || "";
  var box = document.getElementById("camask");
  box.style.display = text ? "" : "none"; box.className = good ? "ok" : "";
}
function loadOverlay() {
  fetch("/overlay").then(function (r) { return r.json(); }).then(function (o) {
    over = o.ok ? o : null;
    if (!o.ok && !marking) { noGrid = true; var why = o.why || "no grid"; cornersSay(why.charAt(0).toUpperCase() + why.slice(1) + " - press 'Mark the board's corners' below the picture"); }
    else if (o.ok && noGrid) { noGrid = false; cornersSay(""); }
    drawGrid();
  }).catch(function () {});
}
function shrink(pts, k) {
  var cx = 0, cy = 0;
  pts.forEach(function (p) { cx += p[0] / 4; cy += p[1] / 4; });
  return pts.map(function (p) { return [cx + (p[0] - cx) * k, cy + (p[1] - cy) * k]; });
}
function path(g, pts, w, h) {
  g.beginPath(); g.moveTo(pts[0][0] * w, pts[0][1] * h);
  for (var i = 1; i < pts.length; i++) { g.lineTo(pts[i][0] * w, pts[i][1] * h); }
  g.closePath();
}
function tag(g, text, x, y, fs, white) {                 // a small name plate
  g.font = "600 " + fs + "px 'Segoe UI Symbol', 'Segoe UI', 'DejaVu Sans', sans-serif";
  var m = g.measureText(text), tw = ((m && m.width) || text.length * fs * 0.6) + 8, th = fs + 5, x0 = x - tw / 2, y0 = y - th / 2;
  g.fillStyle = white ? "rgba(246, 249, 250, 0.94)" : "rgba(9, 14, 19, 0.9)";
  g.strokeStyle = GREEN; g.lineWidth = 1;
  g.beginPath(); g.rect(x0, y0, tw, th); g.fill(); g.stroke();
  g.fillStyle = white ? "#0b1016" : GREEN; g.textAlign = "center"; g.textBaseline = "middle";
  g.fillText(text, x, y + 0.5);
}
function scanning() { return !calm && !marking && !!over && gridEl.checked && game.on && game.need === "move" && !!game.camera && !document.hidden; }
function scanKick() {
  if (scanning() && !scanTimer) { scanTimer = setInterval(function () { if (scanning()) { drawGrid(); } else { clearInterval(scanTimer); scanTimer = null; drawGrid(); } }, 40); }
}
function drawGrid() {
  var w = camEl.clientWidth, h = camEl.clientHeight;
  if (!w || !h) { return; }
  var dpr = window.devicePixelRatio || 1, pw = Math.round(w * dpr), ph = Math.round(h * dpr);
  if (gridCv.width !== pw || gridCv.height !== ph) { gridCv.width = pw; gridCv.height = ph; }
  var g = gridCv.getContext("2d");
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  g.lineJoin = "round";
  if (marking) {
    g.strokeStyle = YELLOW; g.fillStyle = YELLOW; g.lineWidth = 2; g.font = "bold 15px 'Segoe UI', Arial, sans-serif";
    if (marking.length > 1) { g.beginPath(); marking.forEach(function (p, i) { if (i) { g.lineTo(p[0] * w, p[1] * h); } else { g.moveTo(p[0] * w, p[1] * h); } }); g.stroke(); }
    marking.forEach(function (p, i) { g.beginPath(); g.arc(p[0] * w, p[1] * h, 7, 0, 7); g.stroke(); g.fillText(i + 1, p[0] * w + 11, p[1] * h - 9); });
    return;
  }
  if (!gridEl.checked || !over) { return; }
  var fs = Math.max(9, Math.min(13, w / 72)), q, c, cells = over.cells || {};
  // every square
  g.strokeStyle = "rgba(61, 255, 143, 0.6)"; g.lineWidth = 1;
  over.lines.forEach(function (l) { g.beginPath(); g.moveTo(l[0] * w, l[1] * h); g.lineTo(l[2] * w, l[3] * h); g.stroke(); });
  // the edge of the board
  g.save(); g.strokeStyle = GREEN; g.lineWidth = 2.5; g.shadowColor = GREEN; g.shadowBlur = 12;
  [0, 8, 9, 17].forEach(function (i) { var l = over.lines[i]; g.beginPath(); g.moveTo(l[0] * w, l[1] * h); g.lineTo(l[2] * w, l[3] * h); g.stroke(); });
  g.restore();
  // squares waiting for their calibration
  if (cal.on) {
    g.strokeStyle = "#4cc9f0"; g.lineWidth = 2;
    (cal.squares || []).forEach(function (s) { if (cells[s] && s !== cal.sq) { path(g, shrink(cells[s], 0.84), w, h); g.stroke(); } });
  }
  // a box on every square where the robot believes a piece stands
  for (q in cells) {
    if (!lastBoard[q]) { continue; }
    path(g, shrink(cells[q], 0.82), w, h);
    g.fillStyle = "rgba(61, 255, 143, 0.13)"; g.fill();
    g.strokeStyle = GREEN; g.lineWidth = 2; g.stroke();
  }
  // the last move
  var last = (game.on && game.last) || [];
  last.forEach(function (s) {
    if (!cells[s]) { return; }
    path(g, shrink(cells[s], 0.9), w, h);
    g.fillStyle = "rgba(255, 214, 10, 0.26)"; g.fill();
    g.strokeStyle = YELLOW; g.lineWidth = 2.5; g.stroke();
  });
  if (last.length === 2 && over.points[last[0]] && over.points[last[1]]) {
    var a = over.points[last[0]], b = over.points[last[1]], ax = a[0] * w, ay = a[1] * h, bx = b[0] * w, by = b[1] * h, an = Math.atan2(by - ay, bx - ax);
    g.strokeStyle = YELLOW; g.fillStyle = YELLOW; g.lineWidth = 2.5;
    g.beginPath(); g.moveTo(ax, ay); g.lineTo(bx - 9 * Math.cos(an), by - 9 * Math.sin(an)); g.stroke();
    g.beginPath(); g.moveTo(bx, by); g.lineTo(bx - 13 * Math.cos(an - 0.42), by - 13 * Math.sin(an - 0.42)); g.lineTo(bx - 13 * Math.cos(an + 0.42), by - 13 * Math.sin(an + 0.42)); g.closePath(); g.fill();
  }
  // the middle of every square, and the names
  for (q in over.points) {
    c = over.points[q];
    var now = cal.on && q === cal.sq;
    if (now) {
      g.fillStyle = "#ff3b4e"; g.strokeStyle = "#ff3b4e"; g.lineWidth = 2;
      g.beginPath(); g.arc(c[0] * w, c[1] * h, 5, 0, 7); g.fill();
      g.beginPath(); g.arc(c[0] * w, c[1] * h, 13, 0, 7); g.stroke();
    } else if (!lastBoard[q]) {
      g.fillStyle = "rgba(61, 255, 143, 0.9)"; g.beginPath(); g.arc(c[0] * w, c[1] * h, 1.8, 0, 7); g.fill();
      if (namesEl.checked) {
        g.font = "600 " + (fs - 1) + "px 'Segoe UI', Arial, sans-serif"; g.textAlign = "center"; g.textBaseline = "top";
        g.fillStyle = "rgba(0, 0, 0, 0.75)"; g.fillText(q, c[0] * w + 1, c[1] * h + 5);
        g.fillStyle = "rgba(190, 255, 215, 0.95)"; g.fillText(q, c[0] * w, c[1] * h + 4);
      }
    }
  }
  // the name plate of every piece, just below the middle of its square so that the piece itself stays in view
  for (q in cells) {
    var p = lastBoard[q];
    if (!p) { continue; }
    var ys = cells[q].map(function (v) { return v[1] * h; }), drop = (Math.max.apply(null, ys) - Math.min.apply(null, ys)) * 0.3;
    tag(g, glyph(p[0]) + " " + q, over.points[q][0] * w, over.points[q][1] * h + drop, fs, !!p[1]);
  }
  g.textAlign = "left"; g.textBaseline = "alphabetic";
  // the sweep: the camera is watching for a move
  if (scanning()) {
    var t = (Date.now() % 2600) / 2600 * 8;
    g.save(); g.lineCap = "round"; g.shadowColor = GREEN;
    for (var n = 7; n >= 0; n--) {                       // the line itself, and a tail fading out behind it
      var tt = t - n * 0.11;
      if (tt < 0) { continue; }
      var k = Math.min(7, Math.floor(tt)), u = tt - k, l0 = over.lines[9 + k], l1 = over.lines[10 + k];
      g.strokeStyle = n ? "rgba(61, 255, 143, " + (0.34 - n * 0.04) + ")" : "rgba(225, 255, 236, 1)";
      g.lineWidth = n ? 5 : 3; g.shadowBlur = n ? 0 : 18;
      g.beginPath(); g.moveTo((l0[0] + (l1[0] - l0[0]) * u) * w, (l0[1] + (l1[1] - l0[1]) * u) * h);
      g.lineTo((l0[2] + (l1[2] - l0[2]) * u) * w, (l0[3] + (l1[3] - l0[3]) * u) * h); g.stroke();
    }
    g.restore();
  }
}
gridEl.addEventListener("change", function () { keep("grid", gridEl.checked ? "on" : "off"); if (gridEl.checked) { loadOverlay(); } else { drawGrid(); } });
namesEl.addEventListener("change", function () { keep("names", namesEl.checked ? "on" : "off"); drawGrid(); });
window.addEventListener("resize", drawGrid);
// marking the corners: the picture stands still while you click its four corners
function freeze(on) {
  freezeCv.style.display = "none";
  if (!on) { return; }
  try {
    freezeCv.width = camEl.naturalWidth || 1280; freezeCv.height = camEl.naturalHeight || 720;
    freezeCv.getContext("2d").drawImage(camEl, 0, 0, freezeCv.width, freezeCv.height);
    freezeCv.style.display = "";
  } catch (e) {}
}
function cornersStop() { marking = null; freeze(false); gridCv.classList.remove("marking"); document.getElementById("cornersbtn").textContent = "Mark the board's corners"; }
function cornersStart() {
  if (marking) { cornersStop(); cornersSay(""); loadOverlay(); return; }
  marking = []; gridCv.classList.add("marking"); freeze(true);
  document.getElementById("cornersbtn").textContent = "Cancel";
  cornersSay("Click the OUTER corner of the playing squares: 1 of 4 - " + CORNERS[0]);
  drawGrid();
}
gridCv.addEventListener("click", function (e) {
  if (!marking) { return; }
  var r = gridCv.getBoundingClientRect();
  marking.push([(e.clientX - r.left) / r.width, (e.clientY - r.top) / r.height]);
  if (marking.length < 4) {
    cornersSay("Click the OUTER corner of the playing squares: " + (marking.length + 1) + " of 4 - " + CORNERS[marking.length]);
    drawGrid(); return;
  }
  var pts = marking;
  cornersStop();
  post("/camera/corners", {points: pts}).then(function (r) {
    cornersSay(r.ok ? "Saved. Do the green boxes sit on the squares? If not, mark again." : (r.why || "not saved"), r.ok);
    if (r.ok) { setTimeout(function () { if (!marking && document.getElementById("camask").className === "ok") { cornersSay(""); } }, 6000); }
    gridEl.checked = true; keep("grid", "on"); loadOverlay();
  });
});
// ---- the simulator's own picture, under the camera: one picture after the other, about ten a second
var simEl = document.getElementById("simpic"), simOnEl = document.getElementById("simon"), simWrap = document.getElementById("simwrap");
var simOk = true, simBusy = false, simN = 0;
simOnEl.checked = keep("simshow") !== "no";
function simShow() { simWrap.classList.toggle("off", !simOnEl.checked); }
simOnEl.addEventListener("change", function () { keep("simshow", simOnEl.checked ? "yes" : "no"); simShow(); });
simShow();
function simNext() {
  if (simBusy || !simOnEl.checked || !simOk || document.hidden) { return; }
  simBusy = true;
  var pic = new Image();
  pic.onload = function () { simEl.src = pic.src; simBusy = false; };
  pic.onerror = function () { simBusy = false; };
  pic.src = "/sim.jpg?" + (simN++);
}
setInterval(simNext, 50);
function simState(v) {
  if (!v) { return; }
  simOk = v.ok;
  document.getElementById("simnote").style.display = v.ok ? "none" : "";
  simEl.style.display = v.ok ? "" : "none"; document.getElementById("simhud").style.display = v.ok ? "" : "none";
  if (!v.ok) { document.getElementById("simwhy").textContent = "No simulator picture: " + v.why + "."; }
}
function simRetry() { fetch("/sim/retry", {method: "POST", body: "{}"}).then(function () { simOk = true; }); }

function refresh() {
  fetch("/state").then(function (r) { return r.json(); }).then(function (s) {
    busy = s.busy;
    simState(s.sim);
    if (s.white !== armWhite) { build(s.white); loadOverlay(); }
    var cells = boardEl.querySelectorAll("td.sq"), key = JSON.stringify(s.board);
    for (var i = 0; i < cells.length; i++) {
      var p = s.board[cells[i].getAttribute("data-sq")], t = p ? glyph(p[0]) : "";
      if (cells[i].textContent !== t) { cells[i].textContent = t; }
      cells[i].classList.toggle("white", !!(p && p[1])); cells[i].classList.toggle("black", !!(p && !p[1]));
    }
    lastBoard = s.board;
    statusEl.textContent = s.status;
    statusEl.className = s.busy ? "busy" : (/STOP|not done|cannot|unknown|no piece/i.test(s.status) ? "bad" : "");
    var md = document.getElementById("mode");
    md.textContent = s.real ? "Real arm" : "Simulator only"; md.className = "chip" + (s.real ? " real" : "");
    document.getElementById("tab_arm").style.display = s.real ? "" : "none";
    if (!s.real && tab === "arm") { showTab("game"); }
    document.getElementById("log").textContent = s.log.join("\n");
    showGame(s.game);
    showCal(s.cal, s.kinds);
    showSignal();
    showLost(s.board);
    var n = 0; for (var q in s.board) { n++; }
    document.getElementById("hudinfo").textContent = n + " pieces on the board" + (s.game.on && s.game.last.length === 2 ? "\nlast move " + s.game.last[0] + " → " + s.game.last[1] : "");
    if (key !== boardKey) { boardKey = key; drawGrid(); }
    if (s.camera && !camUrl) { camUrl = s.camera; camStart(); loadOverlay(); }
    document.body.classList.toggle("nocam", !s.camera);
  }).catch(function () { statusEl.textContent = "the program on the PC is not answering (is PowerShell still open?)"; statusEl.className = "bad"; });
}

// ---- camera: the Pi's own live video, the very same one its page on port 8000 shows.
// Only one page should show it at a time: with the port 8000 page open as well the Pi sends the video twice, the link
// cannot keep up and the picture falls seconds behind. So this page lets go of the video while its tab is hidden,
// and a click on the picture connects it afresh (which also clears any delay).
var camEl = document.getElementById("cam"), camUrl = null;
var NO_PICTURE = "data:image/gif;base64,R0lGODlhAQABAAAAACH5BAEKAAEALAAAAAABAAEAAAICTAEAOw==";
function camStart() { if (camUrl && !document.hidden) { camEl.src = camUrl + "?t=" + Date.now(); } }
camEl.addEventListener("click", function () { camEl.src = NO_PICTURE; setTimeout(camStart, 150); });
camEl.addEventListener("load", function () { setTimeout(drawGrid, 50); });
document.addEventListener("visibilitychange", function () { if (document.hidden) { camEl.src = NO_PICTURE; } else { camStart(); } });

// ---- moving the hand: every press - of an arrow button on the page or of a key - is one clear step.
// The arrows mean what you see from where you stand: up = away from you, left = to your left.
// "out" / "in": straight away from the arm, or towards it - the base does not turn. "left" / "right": only the base turns.
var STEP_WORD = {behind: {ArrowUp: "out", ArrowDown: "in", ArrowLeft: "left", ArrowRight: "right"},
                 front: {ArrowUp: "in", ArrowDown: "out", ArrowLeft: "right", ArrowRight: "left"}};
var STAND_UP = {behind: "away from the arm", front: "toward the arm"};
var stepMm = parseInt(keep("step"), 10) || 5, stand = STEP_WORD[keep("stand3")] ? keep("stand3") : "behind", lastStep = 0;
var STEP_KEYS = {ArrowUp: 1, ArrowDown: 1, ArrowLeft: 1, ArrowRight: 1, u: 1, d: 1};
function keyName(e) { return e.key.length === 1 ? e.key.toLowerCase() : e.key; }
function stepCmd(k, small) {
  if (k === "u" || k === "d") { var h = small ? 1 : Math.min(stepMm, 3); return "jog 0 0 " + (k === "u" ? h : -h); }     // the height: always small steps
  var word = STEP_WORD[stand][k];
  return word ? "step " + word + " " + (small ? 2 : stepMm) : null;
}
function stepGo(k, small) {
  if (game.on) { statusEl.textContent = "a game is on: stop it first"; return; }
  if (busy || Date.now() - lastStep < 350 || (cal.on && cal.phase !== "adjust")) { return; }      // one step at a time
  var cmd = stepCmd(k, small);
  if (!cmd) { return; }
  lastStep = Date.now(); busy = true;
  send(cmd);
}
function padShow() {
  var pads = document.querySelectorAll(".pad");
  for (var i = 0; i < pads.length; i++) {
    var bs = pads[i].querySelectorAll(".steps button");
    for (var j = 0; j < bs.length; j++) { bs[j].classList.toggle("on", parseInt(bs[j].getAttribute("data-mm"), 10) === stepMm); }
    pads[i].querySelector("select").value = stand;
    pads[i].querySelector(".upis").textContent = "\u25B2 moves the hand " + STAND_UP[stand];
  }
}
(function () {
  var html = "<div class='padgrid'><span></span><button data-k='ArrowUp' title='away from you: the hand goes straight out or in, the base does not turn'>▲</button><span></span><span></span><button class='h' data-k='u' title='higher'>Up</button>"
    + "<button data-k='ArrowLeft' title='to your left: only the base turns'>◄</button><button data-k='ArrowDown' title='toward you'>▼</button><button data-k='ArrowRight' title='to your right: only the base turns'>►</button><span></span><button class='h' data-k='d' title='lower'>Down</button></div>"
    + "<div><div class='steps'>step <button data-mm='2'>2 mm</button><button data-mm='5'>5 mm</button><button data-mm='10'>10 mm</button></div>"
    + "<div style='margin-top: 6px'>I stand <select><option value='behind'>behind the arm</option><option value='front'>in front of the arm (opposite it)</option></select></div>"
    + "<small class='upis'></small></div>";
  var pads = document.querySelectorAll(".pad");
  for (var i = 0; i < pads.length; i++) {
    pads[i].innerHTML = html;
    pads[i].addEventListener("click", function (e) {
      var k = e.target.getAttribute("data-k"), mm = e.target.getAttribute("data-mm");
      if (k) { stepGo(k, e.shiftKey); }
      if (mm) { stepMm = parseInt(mm, 10); keep("step", stepMm); padShow(); }
      if (e.target.blur && (k || mm)) { e.target.blur(); }
    });
    pads[i].querySelector("select").addEventListener("change", function (e) { stand = e.target.value; keep("stand3", stand); padShow(); build(armWhite); e.target.blur(); });
  }
  padShow();
})();
function stopHold() {}                               // (the hand no longer moves while a key is held down: nothing to stop)
keysEl.addEventListener("change", function () {
  cmdEl.disabled = keysEl.checked; document.getElementById("keysbox").classList.toggle("on", keysEl.checked);
  document.getElementById("keychip").style.display = keysEl.checked ? "" : "none";
  if (keysEl.checked) { keysEl.blur(); }
});
document.addEventListener("keydown", function (e) {
  if (!keysEl.checked || game.on || (cal.on && cal.phase !== "adjust")) { return; }
  var t = e.target, typing = t && (t.tagName === "SELECT" || t.tagName === "TEXTAREA" || (t.tagName === "INPUT" && /text|number|range/.test(t.type)));
  if (typing) { return; }
  var k = keyName(e);
  if (k === "o" || k === "c") { e.preventDefault(); if (!e.repeat && !busy) { send(k === "o" ? "open" : "close"); } return; }
  if (!STEP_KEYS[k]) { return; }
  e.preventDefault();
  stepGo(k, e.shiftKey);                             // a key held down keeps stepping: the next step starts when the last is done
});

build(false); refresh(); setInterval(refresh, 300);
</script></body></html>
"""


class StopGame(Exception):
    pass


class WebGame:
    """
    The chess game on the page: play.py's game, but it asks and tells through the page instead of PowerShell,
    and at your turn it watches the camera by itself.
    """
    QUIT = "\x00quit"

    def __init__(self, ctl):
        self.ctl = ctl
        self.on = False
        self.need = None                 # what the page should ask for: "ok", "move", "confirm" or None (the arm is busy)
        self.prompt = ""
        self.camera = False              # is the camera reading the moves? (not in simulator-only mode)
        self.last = []                   # the two squares of the last move, shown on the board
        self.hands = False               # camera test: both sides are moved by hand, the arm stays at rest
        self.side_choice = "auto"        # which colour the arm plays: "white", "black", or "auto" (the camera looks)
        self.undo = False                # can the last move be taken back ("Wrong" on the page)?
        self.tray = []                   # while the board is being set up by hand: the pieces that are off the board
        self.note = ""                   # what the camera sees right now ("watching", "a hand covers the board", ...)
        self.ready = False               # at a turn: has the camera caught up, so that the move can be made now?
        self.side = ""                   # whose move it is, for the sign on the page ("WHITE", "BLACK" or "YOUR")
        self.lines = collections.deque(maxlen=40)
        self.answers = queue.Queue()

    def state(self):
        return dict(on=self.on, need=self.need, prompt=self.prompt, camera=self.camera, last=self.last, lines=list(self.lines),
                    hands=self.hands, undo=self.undo, tray=self.tray,
                    note=self.note if (self.camera and self.need == "move") else "",
                    ready=bool(self.ready or not self.camera), side=self.side)

    # ---- what the game calls
    def say(self, text):
        for line in str(text).splitlines():
            if line.strip():
                self.lines.append(line.strip())

    def wait(self, need, prompt, timeout=None):
        """Show the prompt and wait for an answer from the page. None if the time ran out first."""
        self.need, self.prompt = need, prompt
        try:
            ans = self.answers.get(timeout=timeout)
        except queue.Empty:
            return None
        if ans == self.QUIT:
            raise StopGame()
        return ans

    def ask(self, prompt):
        ans = self.wait("ok", " ".join(str(prompt).replace("Then press Enter.", "Then press OK.").replace("Press Enter to start.", "Then press OK.").split()))
        self.need, self.prompt = None, ""
        return ans

    # ---- what the page calls
    def answer(self, text):
        if not self.on:
            return {"ok": False, "why": "no game is on: press New game"}
        if self.need is None:
            return {"ok": False, "why": "wait: the arm is making its move"}
        self.answers.put(str(text))
        return {"ok": True}

    def stop(self):
        if self.on:
            self.answers.put(self.QUIT)
        return {"ok": True}

    def start(self, level=3, hands=False, side="auto"):
        ctl = self.ctl
        if self.on:
            return {"ok": False, "why": "a game is already on"}
        if ctl.busy or not ctl.q.empty():
            return {"ok": False, "why": "busy: wait until the arm has finished"}
        if len(ctl.s.body) < 32:
            return {"ok": False, "why": "no pieces in the simulator: start the program without the word 'empty'  (py -3.14-64 control.py real web)"}
        try:
            import camera_test as CT
            import play as P
        except SystemExit as e:
            return {"ok": False, "why": str(e)}
        url = view = None
        if ctl.real is not None and getattr(ctl.real.link, "url", None):
            import os
            url = ctl.real.link.url
            if not os.path.exists(CT.CAM_FILE):
                return {"ok": False, "why": "the camera does not know where the board is: run  py -3.14-64 camera_test.py corners  once"}
            try:
                with open(CT.CAM_FILE) as f:
                    saved = json.load(f)
                first = CT.picture(url, 1)
                view = CT.View(saved["corners"], (first.shape[1], first.shape[0]), saved.get("inset", 0))
            except Exception as e:
                return {"ok": False, "why": f"no picture from the camera ({e})"}
        while not self.answers.empty():
            self.answers.get_nowait()
        self.lines.clear()
        self.on, self.need, self.prompt, self.camera, self.last = True, None, "getting ready...", view is not None, []
        self.hands, self.undo, self.tray = bool(hands), False, []
        self.side_choice = side if side in ("white", "black") else "auto"
        threading.Thread(target=self.play, args=(P, CT, url, view, level), daemon=True).start()
        return {"ok": True}

    def play(self, P, CT, url, view, level):
        web, ctl = self, self.ctl

        class PageGame(P.Game):
            def find_side(self, pic):
                """ "Auto": the colour that stands on the arm's side is read from the first picture of the set-up board."""
                now = bool(self.ctl.s.board.robot_plays_white)
                if web.side_choice == "auto" and self.view is not None and pic is not None:
                    seen = CT.arm_side(self.view, pic)
                    name = lambda w: "WHITE" if w else "BLACK"
                    if seen is None:
                        self.say(f"I cannot tell which colour stands on the arm's side: I take it to be {name(now)}. "
                                 "(If that is wrong: Stop game, choose Black or White beside New game.)")
                    else:
                        self.say(f"I see {name(seen)} on the arm's side.")
                        if seen != now:
                            self.ctl.do("side white" if seen else "side black")
                CT.ARM_WHITE = bool(self.ctl.s.board.robot_plays_white)

            def setup(self):
                # New game is only pressed with all 32 pieces set up: no question, straight to the first picture.
                self.ctl.do("rest")
                self.wait_still()
                before = self.picture()
                self.find_side(before)
                return before

            def picture(self):
                return CT.picture(self.url) if self.view is not None else None

            def wait_still(self):
                if self.view is not None:
                    super().wait_still()

            def shows(self, board, move, before, after):
                return self.view is None or super().shows(board, move, before, after)

            def _sim_apply(self, board, move):
                web.last = list(P.squares(move))
                super()._sim_apply(board, move)

            def arm_play(self, board, move):
                web.need, web.prompt = None, "the arm is making its move..."
                web.last = list(P.squares(move))
                return super().arm_play(board, move)

            def look(self, board, before, shots):
                pic = CT.picture(self.url, shots)
                move, sure, _ = CT.read_move(board, CT.changes(self.view, before, pic), self.view)
                return move, sure, pic

            STILL = 1.6                 # two pictures count as "nothing moves" when no square differs by more than this x the noise
            ELSE_MOST = 0.5             # a move is not taken over if other squares changed more than this x the move's own squares
            EDGE_LEVEL, EDGE_SPOTS = 15.0, 6    # this many spots of the strip round the board changed this much: something reaches in
            EDGE_PATIENCE = 10          # ... unless the very same move has stood there for this many looks (it is a thing, not a hand)

            def still(self, a, b):
                ch = CT.changes(self.view, a, b)
                return float(ch.max()) < self.STILL * max(3.0 * float(CT.np.median(ch)), 4.0)

            def watch(self, board, st):
                """
                One look at the board, about once a second. st = {"before": the picture of the position as it is known}.
                Returns (move, calm picture) once a move stands there clearly; else None, and web.note says what is seen.
                Nothing is taken over while something moves, or while a hand (or anything else) covers part of the board.
                """
                np = CT.np
                pic = CT.picture(self.url, 1)
                prev, st["prev"] = st.get("prev"), pic
                if prev is None:
                    return None
                if not self.still(prev, pic):
                    st["last"], web.note = None, "something is moving - waiting"
                    return None
                ch = CT.changes(self.view, st["before"], pic)
                move, sure, noise = CT.read_move(board, ch, self.view)
                if move is None:
                    st["last"], st["fresh"], web.note, web.ready = None, False, "watching - nothing has changed", True
                    return None
                if sure >= 0.75:
                    # A move is taken over only when the picture shows exactly that move and nothing else:
                    #  - nothing changed on other squares (a hand or a sleeve over the board changes many),
                    #  - nothing reaches in over the edge of the board,
                    #  - and it has stood like that, unmoving, for three looks in a row.
                    if CT.else_changed(board, move, ch, self.view, noise) > self.ELSE_MOST:
                        st["last"], web.note = None, "more has changed than one move (a hand over the board?) - waiting"
                        return None
                    st["count"] = st.get("count", 0) + 1 if move == st.get("last") else 1
                    st["last"] = move
                    edge = CT.edge_change(self.view, st["before"], pic, board, move)
                    if sum(v > self.EDGE_LEVEL for v in edge) >= self.EDGE_SPOTS and st["count"] < self.EDGE_PATIENCE:
                        web.note = "something is at the edge of the board (a hand or an arm?) - waiting"
                        return None
                    if st["count"] < 3:
                        web.note = "I see a move - making sure"
                        return None
                    st["last"] = None
                    calm = CT.picture(self.url, 3)
                    ch2 = CT.changes(self.view, st["before"], calm)
                    again, sure, noise2 = CT.read_move(board, ch2, self.view)
                    if (again == move and sure >= 0.75 and self.still(pic, calm)
                            and CT.else_changed(board, move, ch2, self.view, noise2) <= self.ELSE_MOST):
                        web.note = ""
                        return move, calm
                    return None
                st["last"] = None
                over = np.maximum(ch - noise, 0.0)
                if sure >= 0.45:
                    # it looks like a move, though not clearly enough to take it over unasked: say so, and never let it
                    # pass for "the piece was rocking" below (that would make the move vanish from what is compared)
                    web.note, web.ready = f"is it {self.describe(board, move)}? Press 'Read the board now'", True
                    return None
                if st.get("fresh") and float(over.sum()) < 60.0 and int((over > 0).sum()) <= 3:
                    # right after a move, a small change that is no move: the piece was still rocking, or was set straight.
                    # The picture of the position is taken again, so that it does not count against the next move.
                    self.keep("rocking_taken_as_new_start", pic, f"sure {sure:.2f} for {move.uci()}, change {float(over.sum()):.0f}")
                    st["before"], st["fresh"], web.note, web.ready = pic, False, "watching - nothing has changed", True
                    return None
                web.note = ("a hand (or something else) covers the board - waiting" if int((over > 0).sum()) >= 4 or float(over.sum()) > 80.0
                            else "something changed, but it is no clear move - waiting")
                return None

            def human_turn(self, board, before):
                watching = self.view is not None
                colour = "white" if board.turn else "black"
                prompt = (f"Your move ({colour}). Make it on the board and take your hand away - I see it by myself."
                          if watching else f"Your move ({colour}): click your piece on the board here, then the square it goes to.")
                st = dict(before=before, fresh=True)
                web.ready, web.side, web.note = False, "YOUR", "catching up"
                if watching:
                    self.keep("before_your_move", before, board.fen())
                while True:
                    ans = web.wait("move", prompt, 0.6 if watching else None)
                    if ans is None:                                   # nobody pressed anything: look at the board
                        try:
                            seen = self.watch(board, st)
                        except Exception:
                            continue
                        if seen:
                            self.say(f"You played {self.describe(board, seen[0])}")
                            self.keep(f"read_{seen[0].uci()}", seen[1])
                            return seen
                        continue
                    ans = ans.strip()
                    st["last"] = None
                    if ans:                                           # the move itself, clicked or typed
                        typed = P.parse(board, ans)
                        if typed is None:
                            self.say(f"'{ans}' is not a move you can make here.")
                            continue
                        self.say(f"You played {self.describe(board, typed)}")
                        self.wait_still()
                        return typed, self.picture()
                    if not watching:
                        continue
                    move, sure, after = self.look(board, st["before"], 3)     # "I moved": read the board now
                    if move is None or sure < 0.5:
                        self.keep("not_read", after, "nothing seen" if move is None else f"best guess {move.uci()}, sure {sure:.2f}")
                        self.say("I do not see a clear move. Hands away - or click the move on the board here.")
                        continue
                    if sure < 0.75:
                        ans = (web.wait("confirm", f"I think you played {self.describe(board, move)}, but I am not sure. "
                                                   "Press Yes - or click the move you really made on the board here.") or "").strip()
                        if ans:
                            typed = P.parse(board, ans)
                            if typed is None:
                                self.say(f"'{ans}' is not a move you can make here. Let us look again.")
                                continue
                            move = typed
                    self.say(f"You played {self.describe(board, move)}")
                    return move, after

            # ---- camera test: both sides by hand
            def hand_turn(self, board, before, prompt):
                """
                One move made by hand. Returns (move, picture after it, "sure" / "unsure" / "hand"),
                or "wrong" (take the last move back), or "edit" (set the board up by hand on the page).
                """
                watching, t0 = self.view is not None, time.time()
                st = dict(before=before, fresh=True)
                web.ready, web.side, web.note = False, ("WHITE" if board.turn else "BLACK"), "catching up"
                while True:
                    ans = web.wait("move", prompt, 0.6 if watching else None)
                    if ans is None:
                        try:
                            seen = self.watch(board, st)
                        except Exception:
                            continue
                        if seen:
                            return seen[0], seen[1], "sure"
                        continue
                    ans = ans.strip()
                    st["last"] = None
                    if ans in ("wrong", "edit"):
                        if ans == "edit" or web.undo:
                            return ans
                        continue
                    if ans:
                        typed = P.parse(board, ans)
                        if typed is None:
                            self.say(f"'{ans}' is not a move that can be made here. (Board not right? Press Edit board.)")
                            continue
                        return typed, self.picture(), "hand"
                    if not watching:
                        continue
                    move, sure, after = self.look(board, st["before"], 3)     # "I moved": read the board now
                    if move is None or sure < 0.5:
                        if time.time() - t0 > 3.0:                      # (a press that came just after I saw the move myself: nothing to say)
                            self.say("I do not see a clear move. Hands away - or click the move on the board here.")
                        continue
                    return move, after, ("sure" if sure >= 0.75 else "unsure")

            def keep(self, name, pic=None, note=None):
                """Every picture of the test goes into camera_log/<start time>/, and what happened into its log.txt: to tune the reading later."""
                try:
                    import os
                    if not getattr(self, "folder", None):             # a game against the arm keeps its pictures too
                        self.folder, self.shot = os.path.join(CT.HERE, "camera_log", time.strftime("%m%d_%H%M%S") + "_game"), 0
                    if hasattr(self, "shot"):
                        self.shot += 1
                        name = f"{self.shot:03d}_{name}"
                    os.makedirs(self.folder, exist_ok=True)
                    if pic is not None:
                        CT.Image.fromarray(pic.astype(CT.np.uint8)).save(os.path.join(self.folder, name + ".jpg"), quality=92)
                    with open(os.path.join(self.folder, "log.txt"), "a") as f:
                        f.write(f"{name}  {note or ''}\n")
                except Exception:
                    pass

            # the board set up by hand on the page
            def off_board(self):
                s = self.ctl.s
                on = {s.piece_at(f + r) for f in "abcdefgh" for r in "12345678"}
                return [dict(name=n, sym=SYMBOL[s.kind[n]], white=bool(self.ctl.white[n])) for n in s.body if n not in on]

            def put_off(self, name):
                s = self.ctl.s
                k = list(s.body).index(name)
                s.teleport(name, 900.0 + 45.0 * (k // 8), -160.0 + 45.0 * (k % 8), z=0.3)

            def edit_step(self, what, a, b=None):
                s = self.ctl.s
                name = s.piece_at(a) if what in ("mv", "rm") else (a if a in s.body else None)
                if name is not None:
                    if what == "rm":
                        self.put_off(name)
                    elif b and len(b) == 2 and b[0] in "abcdefgh" and b[1] in "12345678":
                        there = s.piece_at(b)
                        if there is not None and there != name:
                            self.put_off(there)
                        s.teleport(name, *s.board.square_xy(b))
                    s.run(0.3)
                self.ctl.refresh()

            def board_from_page(self, white_to_move):
                """The chess position that stands on the page's board now, or (None, what is wrong with it)."""
                chess = P.chess
                kinds = dict(king=chess.KING, queen=chess.QUEEN, rook=chess.ROOK, bishop=chess.BISHOP, knight=chess.KNIGHT, pawn=chess.PAWN)
                b = chess.Board(None)
                for sq, (kind, white) in self.ctl.occupancy.items():
                    b.set_piece_at(chess.parse_square(sq), chess.Piece(kinds[kind], bool(white)))
                b.turn = bool(white_to_move)
                rights = ""
                for white, row, letters in ((True, "1", "KQ"), (False, "8", "kq")):
                    king = b.piece_at(chess.parse_square("e" + row))
                    if king is not None and king.piece_type == chess.KING and king.color == white:
                        for col, letter in zip("ha", letters):
                            rook = b.piece_at(chess.parse_square(col + row))
                            if rook is not None and rook.piece_type == chess.ROOK and rook.color == white:
                                rights += letter
                b.set_castling_fen(rights or "-")
                if len(b.pieces(chess.KING, True)) != 1 or len(b.pieces(chess.KING, False)) != 1:
                    return None, "each side needs exactly one king on the board"
                if b.was_into_check():
                    return None, ("BLACK" if white_to_move else "WHITE") + " is in check but it is not their move: is the turn right?"
                return b, ""

            def edit_board(self):
                """Until the page's board is as the real one. Returns the new position."""
                web.last, web.undo = [], False
                text = ("Edit: click a piece, then the square it should stand on (any square). 'Remove' takes the clicked piece off; "
                        "pieces that are off the board are listed under it - click one, then a square. "
                        "When this board is the same as the real one, press whose move it is.")
                try:
                    while True:
                        web.tray = self.ctl.do(self.off_board)
                        part = (web.wait("edit", text) or "").strip().split(":")
                        if part[0] in ("mv", "put") and len(part) == 3:
                            self.ctl.do(lambda: self.edit_step(part[0], part[1], part[2]))
                        elif part[0] == "rm" and len(part) == 2:
                            self.ctl.do(lambda: self.edit_step("rm", part[1]))
                        elif part[0] == "done" and len(part) == 2:
                            board, problem = self.board_from_page(part[1] == "w")
                            if board is not None:
                                return board
                            self.say(f"That board cannot be: {problem}.")
                finally:
                    web.tray = []

            def run_hands(self):
                import os
                board = P.chess.Board()
                self.folder = os.path.join(CT.HERE, "camera_log", time.strftime("%m%d_%H%M%S"))
                self.say("Camera test: make the moves of BOTH sides by hand, white first. The arm stays at rest.")
                self.ctl.do("rest")
                self.ask("Set all the pieces up in the start position, hands out of the picture. Then press OK.")
                self.wait_still()
                before = self.picture()
                self.find_side(before)
                self.keep("000_start", before)
                n = read = wrong = 0
                backs, told = [], ""                  # backs: how to take the last moves back, the newest last
                fixing = None                         # after "Wrong": (the move the camera said, how it was read)
                while not board.is_game_over():
                    side = "WHITE" if board.turn else "BLACK"
                    web.undo = bool(backs)
                    if fixing is not None:
                        ans = (web.wait("fix", f"Taken back. Click the move {side} really made on the board here (the piece, then the "
                                               "square it went to). Or take one more back, or set the whole board up with Edit board.") or "").strip()
                        turn = ans if ans in ("wrong", "edit") else P.parse(board, ans)
                        if turn is None:
                            self.say("That is not a move that can be made here. (Board not right? Press Edit board.)")
                            continue
                        if not isinstance(turn, str):
                            turn = (turn, self.picture(), "fix")
                    else:
                        turn = self.hand_turn(board, before, f"{told}{side} to move: make it on the board, hand away"
                                              + (" - I see it by myself." if self.view is not None else ", then click it on the board here."))
                    if turn == "wrong":
                        if not backs:
                            continue
                        snap, shown, how = backs.pop()
                        self.ctl.do(lambda: (self.ctl.restore(snap), self.ctl.refresh()))
                        board.pop()
                        web.last = []
                        wrong += how != "hand"                        # a reading that was taken back counts as wrong...
                        self.say(f"Taken back: {shown.uci()}")
                        self.keep(f"{n:03d}_taken_back_{shown.uci()}", None, f"read as {how}")
                        fixing = (shown, how)
                        continue
                    if turn == "edit":
                        board = self.edit_board()
                        backs, fixing, told = [], None, ""
                        self.ask("Board set. Hands out of the picture, then press OK.")
                        self.wait_still()
                        before = self.picture() if self.view is not None else None
                        n += 1
                        self.keep(f"{n:03d}_board_set_by_hand", before, board.fen())
                        self.say(f"Board set by you: {'WHITE' if board.turn else 'BLACK'} to move.")
                        continue
                    move, after, how = turn
                    snap = self.ctl.do(self.ctl.snapshot)
                    text = self.describe(board, move)
                    self.sim_apply(board, move)
                    n += 1
                    if how == "fix":
                        shown, was = fixing
                        if was != "hand" and shown == move:           # ...unless the very same move is put back
                            wrong -= 1
                        self.say(f"{side}: {text}   (corrected by you; the camera said {shown.uci()})   [camera read {read}, wrong {wrong}]")
                        self.keep(f"{n:03d}_{side}_{move.uci()}_corrected", after, f"the camera said {shown.uci()} ({was}), really {move.uci()}")
                        fixing, told, how = None, f"Corrected: {side} {text}.  ", "hand"
                    else:
                        read += how != "hand"
                        self.say(f"{side}: {text}" + {"sure": "", "unsure": "   (not sure)", "hand": "   (clicked by you)"}[how]
                                 + f"   [camera read {read}, wrong {wrong}]")
                        self.keep(f"{n:03d}_{side}_{move.uci()}_{how}", after, board.fen())
                        told = f"I saw: {side} {text}. Not right? Press Wrong.  " if how != "hand" else ""
                    board.push(move)
                    backs.append((snap, move, how))
                    if after is not None:
                        before = after
                web.undo = False
                self.say(f"The game is over: {board.result()}.  The camera read {read} moves, {wrong} of them wrongly.")

        brain = None
        try:
            # the simulator's pieces back on their start squares, for the side the arm plays
            ctl.do(f"side {self.side_choice}" if self.side_choice in ("white", "black") else "reset")
            if self.hands:
                PageGame(ctl, url, view, None, ask=self.ask, say=self.say).run_hands()
                return
            brain = P.Brain(level)
            PageGame(ctl, url, view, brain, ask=self.ask, say=self.say).run()
        except StopGame:
            self.say("Game stopped.")
        except Exception as e:
            self.say(f"The game stopped: {e}")
        finally:
            if brain is not None:
                brain.close()
            self.on, self.need, self.prompt, self.undo, self.tray = False, None, "", False, []


class SimView:
    """
    The simulator's own picture for the page ("What the simulator does", under the camera).

    Every move is made in the simulator first, much faster than the real arm makes it. So the poses of a command
    are noted at steps of the SIMULATOR's time and kept in a line; they are drawn one after the other and the page
    gets the pictures at that same pace in real time. What you see is the move as the real arm is about to make it,
    starting a moment before it does. A try that the simulator undoes (the real arm is not moved) is not shown.
    While nothing happens the picture is simply the simulator as it stands.

    The simulator's thread only notes the poses (that costs it nothing). The pictures are drawn by a thread of their
    own, from a copy of the simulator, and only while a page asks for them. If drawing does not work on this
    computer it is switched off and says why; if it ever stops the whole program, the file MARK is still there at
    the next start and it stays off until "Try again" is pressed.
    """
    W, H, FPS = 640, 360, 20
    VIEW = dict(azimuth=-55.0, elevation=-32.0, distance=0.80, lookat=(0.20, 0.0, 0.05))    # from behind the arm, to its left
    MOST = 1800                 # poses or pictures kept waiting at most (a minute and a half)

    def __init__(self, ctl):
        import os
        self.ctl = ctl
        self.mark = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sim_view_check.txt")
        self.lock = threading.Lock()
        self.todo = collections.deque()                 # (number, seconds it stays on show, pose) of the poses not drawn yet
        self.line = collections.deque()                 # (number, seconds it stays on show, jpeg) of the pictures not shown yet
        self.idle = None                                # the pose to draw while nothing happens
        self.now = None                                 # the jpeg on show
        self.count = 0                                  # number of the next pose
        self.from_n = 0                                 # the first pose of the command that is running
        self.cut = (0, 0)                               # the poses from .. up to (not with) .. belong to a try that was undone
        self.depth = 0                                  # > 0 while a command runs
        self.last_t = None                              # simulator time of the last pose of this command
        self.idle_at = 0.0                              # clock time of the last pose noted while nothing happens
        self.due = 0.0                                  # clock time the next waiting picture goes on show
        self.wanted = 0.0                               # clock time a page last asked for a picture
        self.cost = 0.0                                 # seconds one picture takes to draw
        self.sim = None                                 # the simulator (its model is drawn)
        self.renderer = self.cam = self.data = None
        self.fresh = False                              # "Try again" was pressed: start the drawing anew
        self.wake = threading.Event()
        self.thread = None
        self.error = None
        if os.path.exists(self.mark):
            self.error = "it stopped the program last time, so it is switched off"

    # ---- in the simulator's thread
    def begin(self):
        if self.depth == 0:
            self.from_n = self.count
            self.last_t = None
        self.depth += 1

    def end(self):
        self.depth = max(0, self.depth - 1)

    def cancel(self):
        with self.lock:
            self.cut = (self.from_n, self.count)
            while self.line and self.line[-1][0] >= self.from_n:
                self.line.pop()
            while self.todo and self.todo[-1][0] >= self.from_n:
                self.todo.pop()

    def tick(self, sim):
        """Called after every step of the simulator's controller. Whatever goes wrong here never stops a move."""
        try:
            self._tick(sim)
        except Exception as e:
            self.error = f"it stopped ({type(e).__name__}: {str(e)[:120]})"

    def _tick(self, sim):
        now = time.time()
        if self.error or now - self.wanted > 3.0 or threading.current_thread() is not getattr(self.ctl, "sim_thread", None):
            return
        t = float(sim.d.time)
        if self.depth > 0:                              # a command is running: a pose per 1/FPS of simulator time
            step = None if self.last_t is None else t - self.last_t
            if step is not None and 0.0 <= step < 1.0 / self.FPS:
                return
            hold = 1.0 / self.FPS if step is None or step < 0.0 else min(max(step, 0.03), 1.0)
            self.last_t = t
            with self.lock:
                self.todo.append((self.count, hold, sim.d.qpos.copy()))
                self.count += 1
                while len(self.todo) > self.MOST:
                    self.todo.popleft()
        else:                                           # nothing happens: the simulator as it stands, a few times a second
            if now - self.idle_at < 0.25:
                return
            self.idle_at, self.idle = now, sim.d.qpos.copy()
        self.sim = sim
        if self.thread is None or not self.thread.is_alive():
            self.thread = threading.Thread(target=self.draw, daemon=True)
            self.thread.start()
        self.wake.set()

    # ---- in the drawing thread
    def draw(self):
        """Draws the waiting poses, the oldest first. Whatever goes wrong here never stops a move."""
        while True:
            self.wake.wait(1.0)
            self.wake.clear()
            try:
                while not self.error:
                    with self.lock:
                        job = self.todo.popleft() if self.todo else None
                        while job is not None and len(self.line) < 2 and self.todo and job[1] < self.cost:
                            later = self.todo.popleft()         # drawing is slower than the move: poses are left out, so that it keeps up
                            job = (later[0], job[1] + later[1], later[2])
                        pose = job[2] if job is not None else self.idle
                        if job is None:
                            self.idle = None
                    if pose is None:
                        break
                    pic = self.shot(pose)
                    if pic is None:
                        break
                    with self.lock:
                        if job is None:
                            if not self.line and not self.todo and self.depth == 0:
                                self.now = pic
                        elif not self.cut[0] <= job[0] < self.cut[1]:
                            self.line.append((job[0], job[1], pic))
                            while len(self.line) > self.MOST:
                                self.line.popleft()
            except Exception as e:
                self.error = f"it stopped ({type(e).__name__}: {str(e)[:120]})"

    def shot(self, pose):
        import os
        try:
            t0 = time.time()
            if self.fresh:
                self.fresh, self.renderer = False, None
            if self.renderer is None:
                import io
                import mujoco
                from PIL import Image
                with open(self.mark, "w") as f:
                    f.write("The simulator's picture for the page is being started. If this file stays, starting it stopped the program.\n")
                self.renderer = mujoco.Renderer(self.sim.m, self.H, self.W)
                self.data = mujoco.MjData(self.sim.m)
                self.cam = mujoco.MjvCamera()
                self.cam.azimuth, self.cam.elevation, self.cam.distance = self.VIEW["azimuth"], self.VIEW["elevation"], self.VIEW["distance"]
                self.cam.lookat[:] = self.VIEW["lookat"]
                self.mj, self.io, self.image = mujoco, io, Image
            self.data.qpos[:] = pose
            self.mj.mj_kinematics(self.sim.m, self.data)
            self.mj.mj_camlight(self.sim.m, self.data)
            self.renderer.update_scene(self.data, camera=self.cam)
            buf = self.io.BytesIO()
            self.image.fromarray(self.renderer.render()).save(buf, "JPEG", quality=82)
            if os.path.exists(self.mark):
                os.remove(self.mark)
            self.cost = 0.8 * self.cost + 0.2 * (time.time() - t0) if self.cost else time.time() - t0
            return buf.getvalue()
        except Exception as e:
            self.error = f"this computer cannot draw it ({type(e).__name__}: {str(e)[:120]})"
            try:
                if os.path.exists(self.mark):
                    os.remove(self.mark)
            except OSError:
                pass
            return None

    # ---- what the page calls
    def picture(self):
        """The picture that is due now (jpeg), or None if there is none yet."""
        self.wanted = now = time.time()
        with self.lock:
            if self.due < now - 1.0:                    # nobody looked for a while: go on from here, at the normal pace
                self.due = now
            while self.line and now >= self.due:
                _, hold, self.now = self.line.popleft()
                self.due += hold
            if not self.line and self.due < now:        # the drawing is behind: the next picture is shown as it comes
                self.due = now
            return self.now

    def state(self):
        return {"ok": self.error is None, "why": self.error or "", "waiting": len(self.line) + len(self.todo)}

    def retry(self):
        import os
        try:
            if os.path.exists(self.mark):
                os.remove(self.mark)
        except OSError:
            pass
        self.fresh, self.error = True, None
        return {"ok": True}


class WebCal:
    """
    "Calibrate again" on the page: the arm goes to each chosen square in turn; the hand is set right there with the
    arrow keys and saved. Two ways: point (closed jaws over the middle of an empty square) and pick (open jaws
    around a piece that stands on the square).
    """

    def __init__(self, ctl):
        self.ctl = ctl
        self.on = False
        self.squares, self.i, self.mode, self.kind = [], 0, "point", "pawn"
        self.plan = {}                   # square -> ("point", None) or ("pick", kind of piece)
        self.phase = None                # "moving" (the arm is on its way) or "adjust" (waiting for you)
        self.saved = False               # has this square been saved in this round?
        self.text = ""
        self.lines = collections.deque(maxlen=30)
        self.answers = queue.Queue()

    def state(self):
        b = self.ctl.s.board
        return dict(on=self.on, sq=self.squares[self.i] if self.on and self.i < len(self.squares) else None, i=self.i,
                    n=len(self.squares), mode=self.mode, kind=self.kind, phase=self.phase, saved=self.saved, text=self.text,
                    lines=list(self.lines), fixed=[b.name_of(*c) for c in b.fix], squares=list(self.squares) if self.on else [])

    def start(self, squares, mode, kind, forget):
        ctl = self.ctl
        ok = lambda q: isinstance(q, str) and len(q) == 2 and q[0] in "abcdefgh" and q[1] in "12345678"
        squares = [q for q in dict.fromkeys(squares or []) if ok(q)]
        if self.on:
            return {"ok": False, "why": "a calibration is already running"}
        if ctl.busy or not ctl.q.empty():
            return {"ok": False, "why": "busy: wait until the arm has finished"}
        if not squares:
            return {"ok": False, "why": "choose at least one square on the board first"}
        if mode not in ("auto", "point", "pick") or (kind != "board" and kind not in ctl.s.grips):
            return {"ok": False, "why": "choose how to calibrate, and a kind of piece"}
        b = ctl.s.board
        squares.sort(key=lambda q: b._cell(q))                          # nearest row first, from the arm's left to its right
        # what is done on each square: "auto" picks where the page's board shows a piece and points where it shows none
        stands = {q: ctl.occupancy[q][0] for q in squares if q in ctl.occupancy}
        self.plan = {}
        for q in squares:
            if mode == "point" or (mode == "auto" and q not in stands):
                self.plan[q] = ("point", None)
            else:
                self.plan[q] = ("pick", stands.get(q, "pawn") if (mode == "auto" or kind == "board") else kind)
        while not self.answers.empty():
            self.answers.get_nowait()
        self.lines.clear()
        self.squares, self.i = squares, 0
        self.mode, self.kind = self.plan[squares[0]]
        self.on, self.phase, self.saved, self.text = True, "moving", False, "getting ready..."
        threading.Thread(target=self.run, args=(bool(forget),), daemon=True).start()
        return {"ok": True}

    def answer(self, what):
        if not self.on:
            return {"ok": False, "why": "no calibration is running"}
        if what != "stop" and self.phase != "adjust":
            return {"ok": False, "why": "wait: the arm is moving"}
        self.answers.put(str(what))
        return {"ok": True}

    def run(self, forget):
        ctl, say = self.ctl, self.lines.append
        # the arm stands at the square when the answer begins like this (it may add a note, such as how far the hand leans there)
        went = lambda m: m.startswith(("pointing at", "open jaws around")) and "STOPPED" not in m and "not done" not in m
        try:
            if forget:
                say(ctl.do("cal clear all"))
            for self.i, sq in enumerate(self.squares):
                self.saved = False
                self.mode, self.kind = self.plan[sq]
                while True:
                    self.phase = "moving"
                    self.text = f"{sq}: the arm is going there" + (f" (to pick: a {self.kind} must stand on it)..." if self.mode == "pick" else " (to point: it must be empty)...")
                    if not self.answers.empty() and self.answers.queue[0] == "stop":
                        raise StopGame()
                    msg = ctl.do(f"cal {self.mode} {sq} {self.kind}" if self.mode == "pick" else f"cal point {sq}")
                    if not went(msg):
                        say(f"{sq}: skipped - {msg}")
                        break
                    how = ("the jaw ends are over the middle of the square" if self.mode == "point"
                           else f"the {self.kind} stands exactly between the open jaws, at the right height")
                    need = ("POINT: the square must be empty." if self.mode == "point"
                            else f"PICK: a {self.kind.upper()} must stand on this square.")
                    self.phase = "adjust"
                    arrived = tuple(ctl.s.cmd[:3])                  # where the hand stood when it arrived from rest
                    again = False
                    while True:
                        self.text = (f"{sq}  ({self.i + 1} of {len(self.squares)}).  {need}  "
                                     f"Is the hand right - {how}? Then press Save. "
                                     "If not, move it there with the arrows (the buttons below, or the keys) and then press Save.")
                        what = self.answers.get()
                        if what == "stop":
                            raise StopGame()
                        if what == "saveh" and (self.mode != "point" or abs(ctl.s.cmd[2] - arrived[2]) < 0.5):
                            # the height is only taken from jaws that were set on the board by hand, never from where they arrived
                            say(f"{sq}: not saved - for Save + height first press Down until the closed jaws just touch the board. "
                                "(Plain Save saves the place only.)")
                            continue
                        if what in ("save", "saveh"):
                            import math
                            moved = math.dist(ctl.s.cmd[:3], arrived) > 0.5
                            self.phase, self.text = "moving", f"{sq}: saving..."
                            msg = ctl.do("cal save height" if what == "saveh" else "cal save")
                            say(msg)
                            if msg.startswith("not saved"):
                                self.phase = "adjust"
                                continue
                            self.saved = True
                            # Untouched since it arrived from rest: that is exactly how a game move arrives - done.
                            # Moved with the arrows: those small steps turn the base straight, and its play may have
                            # fallen the other way. So the arm goes to rest and comes back once, to show where a
                            # game move really lands with what was saved.
                            again = moved
                            break
                        if what == "try" and self.mode == "pick":
                            self.phase, self.text = "moving", f"{sq}: trying the grip..."
                            say(f"{sq}: " + ctl.do("cal try"))
                            self.phase = "adjust"
                            continue
                        if what in ("next", "skip"):
                            if not self.saved:
                                say(f"{sq}: skipped, not saved")
                            break
                    if not again:
                        break
            self.text = "done"
            say("Calibration finished.")
        except StopGame:
            say("Calibration stopped.")
        except Exception as e:
            say(f"Calibration stopped: {e}")
        finally:
            self.phase, self.text = "moving", "going back to rest..."
            try:
                ctl.do("cal end")
            except Exception:
                pass
            self.on, self.phase, self.text = False, None, ""


def pi_state(ctl):
    """What the Pi's own page (port 8000) showed: the arm's numbers and log, and the objects its camera sees."""
    link = ctl.real.link if ctl.real is not None else None
    if link is None:
        return {"ok": False, "why": "simulator only: no arm is connected"}
    try:
        if not hasattr(link, "_get"):                                 # the pretend arm
            return {"ok": True, "connected": True, "busy": False, "pos": link.pos(), "log": list(link.sent[-8:]), "dets": [],
                    "ready": False, "note": "pretend arm"}
        st = link._get("/api/state", timeout=3.0)
        arm = st.get("arm", {})
        dets = [dict(id=d.get("id"), label=d.get("label"), conf=d.get("conf"), pickable=bool(d.get("pickable"))) for d in st.get("dets", [])]
        return {"ok": True, "connected": bool(arm.get("connected")), "busy": bool(arm.get("busy")), "action": arm.get("action"),
                "pos": arm.get("pos"), "log": arm.get("log", []), "dets": dets, "ready": bool(st.get("calib", {}).get("ready")),
                "note": st.get("model_error") or ""}
    except Exception as e:
        return {"ok": False, "why": f"the arm's program on the Pi is not answering ({e})"}


def pi_send(ctl, path, data):
    """Hand a command straight to the Pi's program (as its own page did). Returns {"ok", "why"}."""
    import urllib.error
    link = ctl.real.link if ctl.real is not None else None
    if link is None:
        return {"ok": False, "why": "simulator only: no arm is connected"}
    try:
        if not hasattr(link, "_get"):                                 # the pretend arm
            if path == "/api/cmd":
                link.send(data["cmd"])
            return {"ok": True}
        ans = link._get(path, data, timeout=5.0)
        return {"ok": bool(ans.get("ok", True)), "why": ans.get("msg", "")}
    except urllib.error.HTTPError as e:
        try:
            why = json.loads(e.read().decode()).get("msg") or f"refused ({e.code})"
        except Exception:
            why = f"refused ({e.code})"
        return {"ok": False, "why": why}
    except Exception as e:
        return {"ok": False, "why": f"the arm's program on the Pi is not answering ({e})"}


def overlay(ctl):
    """The board's grid, and the middle and the four corners of every square, as fractions of the camera picture (from the marked corners)."""
    try:
        import os
        import camera_test as CT
        if not os.path.exists(CT.CAM_FILE):
            return {"ok": False, "why": "the board's corners are not marked in the camera picture yet"}
        with open(CT.CAM_FILE) as f:
            saved = json.load(f)
        W, H = 1280.0, 720.0
        view = CT.View(saved["corners"], (W, H), saved.get("inset", 0))
        pt = lambda c, r: [round(v, 4) for v in (view.point(c, r)[0] / W, view.point(c, r)[1] / H)]
        lines = [pt(k, 0) + pt(k, 8) for k in range(9)] + [pt(0, k) + pt(8, k) for k in range(9)]
        b = ctl.s.board
        points = {b.name_of(r, c): pt(c + 0.5, r + 0.5) for r in range(8) for c in range(8)}
        cells = {b.name_of(r, c): [pt(c, r), pt(c + 1, r), pt(c + 1, r + 1), pt(c, r + 1)] for r in range(8) for c in range(8)}
        return {"ok": True, "lines": lines, "points": points, "cells": cells}
    except Exception as e:
        return {"ok": False, "why": f"no grid: {e}"}


def save_corners(points):
    """The four corners clicked on the page's camera picture: near-left, near-right, far-right, far-left (seen from behind the arm)."""
    import camera_test as CT
    pts = [[float(p[0]), float(p[1])] for p in points]
    if len(pts) != 4 or any(not (0 <= v <= 1) for p in pts for v in p):
        return {"ok": False, "why": "four points inside the picture are needed"}
    with open(CT.CAM_FILE, "w") as f:
        json.dump({"corners": pts, "inset": 0}, f)
    return {"ok": True}


class Lamp:
    """
    The lamp on the Pi's pin GPIO 17: ON while a game is running and it is NOT your turn to move (the arm is thinking
    or moving, or the camera is catching up); DARK when you may make your move.
    It is switched over the network login to the Pi (no password: that is set up the first time "arm" is run).
    """
    PIN = 17

    def __init__(self, where):
        self.where = where                      # "user@host" of the Pi, or None: no lamp
        self.want, self.is_on, self.told = False, None, False
        if where:
            threading.Thread(target=self.run, daemon=True).start()

    def set(self, on):
        self.want = bool(on)

    def switch(self, on):
        import subprocess
        how = "dh" if on else "dl"
        cmd = f"pinctrl set {self.PIN} op {how} 2>/dev/null || raspi-gpio set {self.PIN} op {how}"
        try:
            done = subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=4", self.where, cmd],
                                  capture_output=True, timeout=10)
            return done.returncode == 0
        except Exception:
            return False

    def run(self):
        while True:
            want = self.want
            if want != self.is_on:
                if self.switch(want):
                    self.is_on = want
                else:
                    if not self.told:
                        self.told = True
                        print("The lamp on GPIO 17 could not be switched (the Pi did not take the command). "
                              "Start everything with 'arm' once, so that the Pi stops asking for a password.")
                    time.sleep(3.0)
            time.sleep(0.1)


def serve(ctl, port=PORT, open_browser=True):
    """Run the page until the program is stopped (Ctrl+C). The commands themselves run in a thread of their own."""
    log = collections.deque(maxlen=12)
    last_alive = [0.0]
    game = WebGame(ctl)
    cal = WebCal(ctl)
    film = SimView(ctl)                 # the simulator's own picture, under the camera
    ctl.film = film
    ctl.s.recorder = film.tick
    import os
    import real_arm as _arm
    if ctl.real is not None and not _arm.OVER_KNOWN:
        log.appendleft(time.strftime("%H:%M:%S  ") + "The Arduino has an OLDER program: run  Desktop\\chess_robot_sim\\arm upload")
    real_pi = ctl.real is not None and getattr(ctl.real.link, "url", None)
    lamp = Lamp(os.environ.get("CHESS_PI", "junior_project@chessarm.local") if real_pi else None)

    def watch():
        seen = None
        while ctl.running:
            if ctl.status != seen:
                seen = ctl.status
                if not seen.startswith("working:"):
                    log.appendleft(time.strftime("%H:%M:%S  ") + seen)
            # a held key must keep reporting in: if the page went away, the hand stops
            if ctl.hold_dir is not None and time.time() - last_alive[0] > 1.2:
                ctl.hold_dir = None
            # the lamp: on while a game is running and you may not move, dark when you may
            your_go = game.need == "move" and (game.ready or not game.camera)
            lamp.set(game.on and not your_go)
            time.sleep(0.1)

    camera = None
    if ctl.real is not None and getattr(ctl.real.link, "url", None):
        camera = ctl.real.link.url.rstrip("/") + "/video"          # the same live video as the Pi's own page

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, data, kind="application/json", code=200):
            body = data if isinstance(data, bytes) else json.dumps(data).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path.split("?")[0] == "/":
                return self.reply(PAGE.encode("utf-8"), "text/html; charset=utf-8")
            if self.path.startswith("/state"):
                board = {sq: [SYMBOL[o[0]], bool(o[1])] for sq, o in ctl.occupancy.items()}
                return self.reply(dict(board=board, status=ctl.status, busy=bool(ctl.busy or not ctl.q.empty()),
                                       real=ctl.real is not None, log=list(log), camera=camera, game=game.state(),
                                       cal=cal.state(), kinds=list(ctl.s.grips), white=bool(ctl.s.board.robot_plays_white),
                                       sim=film.state()))
            if self.path.startswith("/sim.jpg"):
                pic = film.picture()
                return self.reply(pic, "image/jpeg") if pic else self.reply(b"", "text/plain", code=204)
            if self.path.startswith("/overlay"):
                return self.reply(overlay(ctl))
            if self.path.startswith("/pi/state"):
                return self.reply(pi_state(ctl))
            self.reply({"ok": False}, code=404)

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                data = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                data = {}
            path = self.path.split("?")[0]
            if path == "/stop":
                ctl.hold_dir = None
                while not ctl.q.empty():
                    try:
                        item = ctl.q.get_nowait()
                    except Exception:
                        break
                    if isinstance(item, tuple):                       # somebody is waiting for this one: tell them
                        item[1].append("stopped - not done")
                        item[2].set()
                ctl.stop()
                return self.reply({"ok": True})
            if path == "/sim/retry":
                return self.reply(film.retry())
            if path == "/release":
                ctl.hold_dir = None
                return self.reply({"ok": True})
            if path == "/alive":
                last_alive[0] = time.time()
                return self.reply({"ok": True})
            if path == "/hold":
                d = data.get("d")
                if not (isinstance(d, list) and len(d) == 3 and all(v in (-1, 0, 1) for v in d) and any(d)):
                    return self.reply({"ok": False, "why": "bad direction"})
                if ctl.busy or not ctl.q.empty():
                    return self.reply({"ok": False, "why": "busy"})
                last_alive[0] = time.time()
                ctl.hold_dir = tuple(d)
                ctl.q.put(f"hold {d[0]} {d[1]} {d[2]}")
                return self.reply({"ok": True})
            if path in ("/pi/cmd", "/pi/pick"):
                if game.on or cal.on:
                    return self.reply({"ok": False, "why": "a game or a calibration is running: stop it first"})
                if ctl.busy or not ctl.q.empty():
                    return self.reply({"ok": False, "why": "busy: wait until the arm has finished"})
                if path == "/pi/cmd":
                    text = str(data.get("cmd", "")).strip()
                    if not text:
                        return self.reply({"ok": False, "why": "nothing to send"})
                    return self.reply(pi_send(ctl, "/api/cmd", {"cmd": text}))
                return self.reply(pi_send(ctl, "/api/pick", {"id": data.get("id")} if data.get("id") is not None else {"name": str(data.get("name", ""))}))
            if path == "/cal/start":
                if game.on:
                    return self.reply({"ok": False, "why": "a game is on: stop it first"})
                return self.reply(cal.start(data.get("squares"), data.get("mode"), data.get("kind") or "pawn", data.get("forget")))
            if path == "/cal/answer":
                return self.reply(cal.answer(data.get("a")))
            if path == "/camera/corners":
                if game.on:
                    return self.reply({"ok": False, "why": "a game is on: stop it first"})
                try:
                    return self.reply(save_corners(data.get("points") or []))
                except Exception as e:
                    return self.reply({"ok": False, "why": str(e)})
            if cal.on and path == "/game/start":
                return self.reply({"ok": False, "why": "a calibration is running: stop it first"})
            if cal.on and path == "/hold" and cal.phase != "adjust":
                return self.reply({"ok": False, "why": "wait: the arm is moving"})
            if cal.on and path == "/cmd":
                word = str(data.get("cmd", "")).strip().split(" ")[0].lower()
                if cal.phase != "adjust" or word not in ("jog", "step", "open", "close"):
                    return self.reply({"ok": False, "why": "a calibration is running: only the arrow keys, U / D and O / C work now"})
            if path == "/game/start":
                return self.reply(game.start(int(data.get("level") or 3), bool(data.get("hands")), str(data.get("side") or "auto")))
            if path == "/game/stop":
                return self.reply(game.stop())
            if path == "/game/answer":
                return self.reply(game.answer(data.get("text", "")))
            if game.on and path == "/hold":
                return self.reply({"ok": False, "why": "a game is on"})
            if path == "/cmd":
                text = str(data.get("cmd", "")).strip()
                if not text:
                    return self.reply({"ok": False, "why": "nothing to do"})
                if game.on and (game.need is None or text.split()[0].lower() not in ("rest", "open", "close", "unfold", "fold", "speed")):
                    return self.reply({"ok": False, "why": "a game is on: only Rest / Open / Close work now, and only at your turn (Stop game ends it)"})
                if ctl.busy or not ctl.q.empty():
                    return self.reply({"ok": False, "why": "busy: wait until the arm has finished (or press STOP)"})
                ctl.q.put(text)
                return self.reply({"ok": True})
            self.reply({"ok": False}, code=404)

    threading.Thread(target=ctl.loop, daemon=True).start()
    threading.Thread(target=watch, daemon=True).start()
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    url = f"http://localhost:{port}"
    print(f"\nThe control page is at  {url}   (leave this window open; Ctrl+C here ends it)")
    if open_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        ctl.hold_dir = None
        ctl.running = False
        if lamp.where:
            lamp.switch(False)
        server.server_close()
