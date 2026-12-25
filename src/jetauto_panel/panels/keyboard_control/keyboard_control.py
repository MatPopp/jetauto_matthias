"""Keyboard and mouse control like in a first person game. Knows nothing about ROS.

A button opens a large picture, a click into it captures the mouse (pointer lock). While captured, `report` is set 10
times per second and at every key press: JSON {run, keys, taps, x, y} or {run, end}. `run` is new with every capture.
Only the latest value reaches Python, so a short tap is counted (taps: key -> presses so far), as the mouse way adds up.
Esc, another window or tab, or `state` with active = false for this run end it.
"""
import json

import panel as pn
import param
from panel.custom import JSComponent

pn.extension()


class KeyboardControl(JSComponent):
    src = param.String(default='', doc='URL of the picture')
    report = param.String(default='', doc='from the browser')
    state = param.String(default='', doc='show()')

    def show(self, run, active, text):
        self.state = json.dumps({'run': run, 'active': active, 'text': text})

    _esm = """
    const KEYS = ["KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE", "Digit2", "Space"]
    // The keys for the gripper go by their letter: on a German keyboard Y is where Z is on an English one
    const LETTERS = { y: "Close", c: "Open" }
    const HELP = "W A S D drive  ·  mouse turns and tilts  ·  Q / E turn the arm  ·  Y close / C open the gripper  ·  2 look ahead  ·  Space stop  ·  Esc leave"

    export function render({ model }) {
      const make = (tag, css, text) => {
        const e = document.createElement(tag)
        e.style.cssText = css
        if (text) e.textContent = text
        return e
      }
      const root = make("div", "")
      const open = make("button", "padding:7px 16px; border:1px solid #2f7fd6; border-radius:5px; background:#2f7fd6; color:white; cursor:pointer; font:14px sans-serif", "Keyboard control")
      const screen = make("div", "display:none; position:fixed; inset:0; z-index:10000; background:#111; color:white; font:15px sans-serif; flex-direction:column; align-items:center")
      const indicator = make("div", "padding:8px 16px; margin:8px; border-radius:5px; background:#555; font-weight:bold", "")
      const picture = make("img", "flex:1; min-height:0; width:100%; object-fit:contain; cursor:crosshair")
      const help = make("div", "padding:8px; color:#bbb", HELP)
      const close = make("button", "position:absolute; right:12px; top:10px; padding:6px 14px; cursor:pointer", "Close")
      screen.append(indicator, picture, help, close)
      root.append(open, screen)

      let run = null, timer = null, x = 0, y = 0, taps = {}
      const held = new Set()
      const say = (text, on) => { indicator.textContent = text; indicator.style.background = on ? "#1c8a3c" : "#555" }
      const send = () => { if (run) model.report = JSON.stringify({ run, keys: [...held], taps, x, y, n: performance.now() }) }

      function stop() {                 // gives up the control
        if (run) model.report = JSON.stringify({ run, end: true })
        run = null
        clearInterval(timer)
        held.clear()
        if (document.pointerLockElement) document.exitPointerLock()
        say("Click into the picture to take control", false)
      }
      function shut() {
        stop()
        screen.style.display = "none"
        picture.removeAttribute("src")
      }

      function onKey(event) {
        const name = LETTERS[event.key.toLowerCase()] || (KEYS.includes(event.code) ? event.code : null)
        if (!run || !name) return
        event.preventDefault()
        event.stopPropagation()
        const down = event.type === "keydown"
        if (down && event.repeat) return
        if (down) {
          held.add(name)
          taps[name] = (taps[name] || 0) + 1
        } else {
          held.delete(name)
        }
        send()
      }
      function onMouse(event) {
        if (!run) return
        const limit = (v) => Math.max(-200, Math.min(200, v))     // browsers sometimes report wild jumps
        x += limit(event.movementX)
        y += limit(event.movementY)
      }
      function onLock() {
        const locked = picture.getRootNode().pointerLockElement === picture
        if (locked && !run) {
          run = Math.random().toString(36).slice(2)
          x = y = 0
          taps = {}
          held.clear()
          say("Starting ...", false)
          send()
          timer = setInterval(send, 100)
        } else if (!locked && run) {
          shut()                        // Esc, or the browser took the mouse back
        }
      }
      const away = () => { if (run) shut() }
      const hidden = () => { if (document.hidden) away() }

      const listeners = [[window, "keydown", onKey], [window, "keyup", onKey], [document, "mousemove", onMouse],
                         [document, "pointerlockchange", onLock], [window, "blur", away], [window, "pagehide", away],
                         [document, "visibilitychange", hidden]]
      for (const [target, name, f] of listeners) target.addEventListener(name, f, true)

      open.onclick = () => {
        open.blur()
        screen.style.display = "flex"
        picture.src = model.src
        say("Click into the picture to take control", false)
      }
      picture.onclick = () => { if (!run) picture.requestPointerLock() }
      close.onclick = shut

      model.on("state", () => {
        const s = JSON.parse(model.state || "{}")
        if (!run || s.run !== run) return
        if (s.active) {
          say(s.text, true)
        } else {                       // the robot ended it, or did not start it
          const text = s.text
          stop()
          say(text + "  Click into the picture to try again.", false)
        }
      })
      model.on("remove", () => {
        shut()
        for (const [target, name, f] of listeners) target.removeEventListener(name, f, true)
      })
      return root
    }
    """
