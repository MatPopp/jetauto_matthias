"""Keyboard and mouse control like in a first person game. Knows nothing about ROS.

A button opens a large picture with a crosshair in the middle, a click into it captures the mouse (pointer lock). While
captured, `report` is set (or sent through `socket`) 20 times per second and at every key press: JSON {run, keys, taps, drive, x, y, choice} or
{run, end}; drive is, for W A S D, the share of the last 0.5 s the key was held, so that tapping gives a steady speed;
a mouse button counts as the key "Click". A right click releases the pointer and opens a menu, the choice arrives as
choice = {n: counts up, action, w, h: picture size in pixels, u, v: the crosshair in those pixels}; the choice captures
the pointer again. `run` is new with every capture.
While Ctrl is held, the mouse moves the crosshair instead: nothing is added to x, y and no drive key counts.
Only the latest value reaches Python, so a short tap is counted (taps: key -> presses so far), as the mouse way adds up.
Esc, another window or tab, or `state` with active = false for this run end it.

The large picture covers the window. Inside an element with the attribute data-keyboard-area it covers only that
element, and it ends when the button is not displayed any more (another view was chosen).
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
    socket = param.String(default='', doc='path of a WebSocket for the reports, each has to be answered. Empty: `report`')
    actions = param.List(default=[], item_type=str, doc='names in the right-click menu')
    needs_object = param.List(default=[], item_type=str, doc='those that can only be chosen while `holding`')
    holding = param.Boolean(default=False, doc='something is in the gripper')

    def show(self, run, active, text, busy=False):
        self.state = json.dumps({'run': run, 'active': active, 'text': text, 'busy': busy})

    _esm = """
    const KEYS = ["KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE", "Digit2", "Space"]
    // The keys for the gripper go by their letter: on a German keyboard Y is where Z is on an English one
    const LETTERS = { y: "Close", c: "Open" }
    const HELP = "W A S D drive  ·  mouse turns and tilts  ·  Q / E turn the arm  ·  Y close / C open the gripper  ·  2 look ahead  ·  Space stop  ·  right click: actions  ·  hold Ctrl: move the crosshair  ·  Esc leave"
    const DRIVE = ["KeyW", "KeyA", "KeyS", "KeyD"]
    const WINDOW = 500                 // ms the drive keys are averaged over

    // Sends reports, the next one only after the answer to the last: what is not sent yet is replaced by the newest. So
    // nothing old can wait on the way, however slow the other side is. create() -> WebSocket
    export function reporter(create) {
      let socket = null, waiting = false, next = null
      function flush() {
        if (next === null || waiting || !socket || socket.readyState !== 1) return
        const text = next
        next = null
        waiting = true
        socket.send(text)
      }
      function connect() {
        if (socket && socket.readyState < 2) return
        const mine = socket = create()
        waiting = false
        mine.onopen = flush
        mine.onmessage = () => { if (mine === socket) { waiting = false; flush() } }
        mine.onclose = () => { if (mine === socket) { socket = null; waiting = false; next = null } }
      }
      return {
        connect,
        send(text) { next = text; connect(); flush() },
        close() { if (socket) socket.close() },
      }
    }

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
      // the picture keeps its shape inside the area: its middle is the middle of the area, where the crosshair is
      const area = make("div", "flex:1; min-height:0; width:100%; position:relative")
      const picture = make("img", "position:absolute; inset:0; width:100%; height:100%; object-fit:contain")
      const cross = make("div", "position:absolute; left:50%; top:50%; width:18px; height:18px; transform:translate(-50%,-50%); pointer-events:none; opacity:0.75")
      for (const size of ["left:8px; top:0; width:2px; height:6px", "left:8px; bottom:0; width:2px; height:6px",
                          "left:0; top:8px; width:6px; height:2px", "right:0; top:8px; width:6px; height:2px"]) {
        cross.append(make("div", "position:absolute; background:white; box-shadow:0 0 2px black; " + size))
      }
      const menu = make("div", "display:none; position:absolute; left:calc(50% + 16px); top:calc(50% + 16px); z-index:1; min-width:150px; background:#222; border:1px solid #666; border-radius:5px; padding:4px 0; box-shadow:0 3px 10px black")
      menu.setAttribute("role", "menu")
      area.append(picture, cross, menu)
      const help = make("div", "padding:8px; color:#bbb", HELP)
      const close = make("button", "position:absolute; right:12px; top:10px; padding:6px 14px; cursor:pointer", "Close")
      screen.append(indicator, area, help, close)
      root.append(open, screen)

      let run = null, timer = null, x = 0, y = 0, taps = {}
      let aiming = false           // Ctrl is held: the mouse moves the crosshair
      let aim = { x: 0, y: 0 }     // the crosshair from the middle of the picture, in screen pixels
      // picture pixels per screen pixel; the picture keeps its shape inside its element
      const size = () => ({ w: picture.naturalWidth || 640, h: picture.naturalHeight || 400 })
      const zoom = () => Math.max(size().w / (picture.clientWidth || size().w), size().h / (picture.clientHeight || size().h))
      function place(dx, dy) {     // moves the crosshair, not beyond the picture
        const limit = (v, most) => Math.max(-most, Math.min(most, v))
        aim = { x: limit(aim.x + dx, size().w / zoom() / 2), y: limit(aim.y + dy, size().h / zoom() / 2) }
        cross.style.left = "calc(50% + " + aim.x + "px)"
        cross.style.top = "calc(50% + " + aim.y + "px)"
      }
      function center() { aim = { x: 0, y: 0 }; place(0, 0) }
      function setAiming(on) {
        if (on === aiming) return
        aiming = on
        if (on) {                  // the robot stands while aiming (and Ctrl+W would close the tab)
          held.clear()
          presses = []
          send()
        } else if (!free) {        // with the menu open the crosshair stays on the chosen spot
          center()
        }
      }
      let free = false             // the pointer is released on purpose (menu), the control goes on
      let choice = { n: 0 }
      let busy = false             // an action from the menu has the robot
      const held = new Set()
      let presses = []             // of the drive keys in the last WINDOW: {key, from, to: null while held}
      function shares(now) {
        const drive = {}
        presses = presses.filter((p) => p.to === null || p.to > now - WINDOW)
        for (const p of presses) {
          const time = (p.to === null ? now : p.to) - Math.max(p.from, now - WINDOW)
          drive[p.key] = Math.min(1, (drive[p.key] || 0) + time / WINDOW)
        }
        return drive
      }
      const say = (text, on) => { indicator.textContent = text; indicator.style.background = on ? "#1c8a3c" : "#555" }
      const direct = model.socket ? reporter(() => {
        const url = new URL(model.socket, document.baseURI)
        url.protocol = url.protocol === "https:" ? "wss:" : "ws:"
        return new WebSocket(url)
      }) : null
      const put = (report) => { if (direct) direct.send(JSON.stringify(report)); else model.report = JSON.stringify(report) }
      const send = () => { if (run) put({ run, keys: [...held], taps, drive: shares(performance.now()), x, y, choice, n: performance.now() }) }
      const locked = () => picture.getRootNode().pointerLockElement === picture
      function lock() {
        const wanted = picture.requestPointerLock()
        if (wanted && wanted.catch) wanted.catch(() => {})     // refused: a click into the picture tries again
      }
      function closeMenu() {
        menu.style.display = "none"
        if (!aiming) center()
      }
      function openMenu() {
        held.clear()                  // the robot stops
        presses = []
        free = true
        menu.style.left = "calc(50% + " + (aim.x + 16) + "px)"
        menu.style.top = "calc(50% + " + (aim.y + 16) + "px)"
        menu.style.display = "block"
        send()
        document.exitPointerLock()
      }
      for (const name of model.actions) {
        const item = make("div", "padding:8px 16px; white-space:nowrap", name)
        item.setAttribute("role", "menuitem")
        const off = () => model.needs_object.includes(name) && !model.holding
        const look = () => {
          item.textContent = off() ? name + " (nothing held)" : name
          item.setAttribute("aria-disabled", off() ? "true" : "false")
          item.style.color = off() ? "#777" : "white"
          item.style.cursor = off() ? "default" : "pointer"
        }
        look()
        model.on("holding", look)
        item.onmouseenter = () => { if (!off()) item.style.background = "#2f7fd6" }
        item.onmouseleave = () => { item.style.background = "" }
        item.onclick = (event) => {
          event.stopPropagation()
          if (off() || !run) return
          const spot = (value, offset, most) => Math.round(Math.max(0, Math.min(most - 1, value / 2 + offset * zoom())))
          choice = { n: choice.n + 1, action: name, w: picture.naturalWidth, h: picture.naturalHeight,
                     u: spot(size().w, aim.x, size().w), v: spot(size().h, aim.y, size().h) }
          closeMenu()
          send()
          lock()
        }
        menu.append(item)
      }


      // the element the picture covers, if the page names one; also through the shadow roots around this component
      function findArea() {
        for (let e = root; e; e = e.parentElement || (e.getRootNode && e.getRootNode().host))
          if (e.hasAttribute && e.hasAttribute("data-keyboard-area")) return e
        return null
      }
      let cover = null
      function fit() {
        if (!cover || screen.style.display === "none") return
        const r = cover.getBoundingClientRect()
        Object.assign(screen.style, { left: r.left + "px", top: r.top + "px", width: r.width + "px", height: r.height + "px",
                                      right: "auto", bottom: "auto" })
      }
      const resized = new ResizeObserver(fit)
      new IntersectionObserver((entries) => {       // another view was chosen
        if (cover && screen.style.display !== "none" && !root.getClientRects().length) shut()
      }).observe(root)

      function stop() {                 // gives up the control
        if (run) put({ run, end: true })
        run = null
        clearInterval(timer)
        held.clear()
        presses = []
        free = false
        aiming = false
        closeMenu()
        if (document.pointerLockElement) document.exitPointerLock()
        say("Click into the picture to take control", false)
      }
      function shut() {
        stop()
        screen.style.display = "none"
        picture.removeAttribute("src")
        resized.disconnect()
      }

      function onKey(event) {
        if (run && free && event.key === "Escape") { shut(); return }
        if (run && event.key === "Control") { setAiming(event.type === "keydown"); return }
        if (run && free) return        // the menu is open
        const name = LETTERS[event.key.toLowerCase()] || (KEYS.includes(event.code) ? event.code : null)
        if (!run || !name) return
        event.preventDefault()
        event.stopPropagation()
        const down = event.type === "keydown"
        if (down && aiming) return
        if (down && event.repeat) return
        if (name === "Space") presses = []
        if (DRIVE.includes(name)) {
          if (down) presses.push({ key: name, from: performance.now(), to: null })
          else for (const p of presses) if (p.key === name && p.to === null) p.to = performance.now()
        }
        if (down) {
          held.add(name)
          taps[name] = (taps[name] || 0) + 1
        } else {
          held.delete(name)
        }
        send()
      }
      function onButton(event) {
        if (!run || !locked()) return
        event.preventDefault()
        event.stopPropagation()
        taps.Click = (taps.Click || 0) + 1        // ends an action that runs
        send()
        // the right button opens the menu, unless an action runs: then it only stops that
        if (event.button === 2 && !busy) openMenu()
      }
      function onMouse(event) {
        if (!run || !locked()) return
        const limit = (v) => Math.max(-200, Math.min(200, v))     // browsers sometimes report wild jumps
        setAiming(event.ctrlKey)   // also if Ctrl was pressed or released while the menu was open
        if (aiming) {
          place(limit(event.movementX), limit(event.movementY))
          return
        }
        x += limit(event.movementX)
        y += limit(event.movementY)
      }
      function onLock() {
        if (locked() && run) {
          free = false
          closeMenu()
        } else if (locked()) {
          run = Math.random().toString(36).slice(2)
          x = y = 0
          taps = {}
          choice = { n: 0 }
          busy = false
          held.clear()
          presses = []
          aiming = false
          center()
          say("Starting ...", false)
          send()
          timer = setInterval(send, 50)
        } else if (run && !free) {
          shut()                        // Esc, or the browser took the mouse back
        }
      }
      const away = () => { if (run) shut() }
      const hidden = () => { if (document.hidden) away() }
      // Ctrl+W closes the tab and cannot be prevented: the browser asks first while the control is on
      const leaving = (event) => { if (run) { event.preventDefault(); event.returnValue = "" } }

      const listeners = [[window, "keydown", onKey], [window, "keyup", onKey], [document, "mousemove", onMouse],
                         [document, "mousedown", onButton],
                         [document, "pointerlockchange", onLock], [window, "blur", away], [window, "pagehide", away],
                         [document, "visibilitychange", hidden], [window, "beforeunload", leaving],
                         [window, "resize", fit], [window, "scroll", fit]]
      for (const [target, name, f] of listeners) target.addEventListener(name, f, true)

      open.onclick = () => {
        open.blur()
        screen.style.display = "flex"
        if (direct) direct.connect()
        cover = findArea()
        if (cover) { resized.observe(cover); fit() }
        picture.src = model.src
        say("Click into the picture to take control", false)
      }
      // a click into the picture: take control, or capture the pointer again after the menu
      area.onclick = () => { if (!locked()) { closeMenu(); lock() } }
      screen.oncontextmenu = (event) => event.preventDefault()
      close.onclick = shut

      model.on("state", () => {
        const s = JSON.parse(model.state || "{}")
        if (!run || s.run !== run) return
        if (s.active) {
          busy = !!s.busy
          say(s.text, true)
          indicator.style.background = busy ? "#b26a00" : "#1c8a3c"
          if (busy) closeMenu()
        } else {                       // the robot ended it, or did not start it
          const text = s.text
          stop()
          say(text + "  Click into the picture to try again.", false)
        }
      })
      model.on("remove", () => {
        shut()
        if (direct) direct.close()
        for (const [target, name, f] of listeners) target.removeEventListener(name, f, true)
      })
      return root
    }
    """
