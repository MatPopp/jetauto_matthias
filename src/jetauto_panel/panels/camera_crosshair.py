#!/usr/bin/env python3
# encoding: utf-8
"""Video pane with a crosshair: a left click / tap sets it, Python can set, move and remove it.

Shows an image or an MJPEG stream (e.g. from the web video server of ROS). No robot logic in here, the
component only reports where the user clicked. Positions are in **image pixels** of the stream, not
screen pixels, so they do not depend on how large the pane is shown.

    camera = CameraCrosshair(src="http://robot:8080/stream?topic=/depth_cam/rgb0/image_raw")
    camera.param.watch(lambda event: print(camera.clicked_position), "clicked")
    camera.set_crosshair(320, 200, color="#00ff00", label="target")
    camera.clear_crosshair()

A right click or a long touch (about 0.5 s) opens a menu with the names in `actions`; the choice arrives in `chosen`:

    camera.actions = ["Look Here", "Move Here", "Grip Object"]
    camera.param.watch(lambda event: print(camera.chosen_action), "chosen")    # ("Look Here", (x, y))

Demo (own page, port 22223):

    python -m jetauto_panel.panels.camera_crosshair /depth_cam/rgb0/image_raw     # topic of the web video server on this robot
    python -m jetauto_panel.panels.camera_crosshair http://host/picture.jpg       # or any image / stream URL
    python -m jetauto_panel.panels.camera_crosshair /image_raw "Look here" Photo  # with these menu items (default: Look Here, Move Here, Grip Object)

The items belong to whoever uses the pane: every instance has its own `actions`, and they can be changed at any
time from Python.
"""
import json
import sys

import panel as pn
import param
from panel.custom import JSComponent

pn.extension()

DEMO_ACTIONS = ("Look Here", "Move Here", "Grip Object")      # what the demo offers, the component has none


class CameraCrosshair(JSComponent):

    src = param.String(default="", doc="URL of the image or MJPEG stream")

    image_width = param.Integer(default=640, bounds=(1, None),
                                doc="Size of the image in pixels, until the browser knows the real one")
    image_height = param.Integer(default=400, bounds=(1, None))

    pause_hidden = param.Boolean(default=False, doc="The stream is only loaded while the pane is displayed")

    clicked = param.String(default="", doc='Last click as JSON {"x", "y", "n"}, "n" counts the clicks')

    crosshair = param.String(default="", doc='JSON {"x", "y", "color", "label"}, empty = none. '
                                              'Use set_crosshair() and clear_crosshair().')

    line = param.String(default="", doc='JSON {"points": [[x, y], ...], "color"} in image pixels, empty = none. '
                                         'Use set_line() and clear_line().')

    actions = param.List(default=[], item_type=str,
                         doc="Names in the context menu (right click or long touch), none = no menu")

    chosen = param.String(default="", doc='Last menu choice as JSON {"action", "x", "y", "n"}, x and y: where the '
                                          'menu was opened, in image pixels')

    _esm = """
    export function render({ model }) {
      const wrap = document.createElement("div")
      wrap.style.cssText = "position:relative; width:100%; line-height:0; user-select:none; " +
                           "touch-action:manipulation; -webkit-touch-callout:none; cursor:crosshair; overflow:hidden"

      const img = document.createElement("img")
      img.draggable = false
      img.style.cssText = "display:block; width:100%; height:100%"
      wrap.appendChild(img)

      // The crosshair sits in percent of the pane, so it stays on the same spot of the image when
      // the pane is resized. Its own size is in screen pixels.
      const overlay = document.createElement("div")
      overlay.style.cssText = "position:absolute; left:0; top:0; width:100%; height:100%; pointer-events:none"
      wrap.appendChild(overlay)

      const SVG = "http://www.w3.org/2000/svg"
      const drawing = document.createElementNS(SVG, "svg")
      drawing.setAttribute("preserveAspectRatio", "none")
      drawing.style.cssText = "position:absolute; left:0; top:0; width:100%; height:100%"
      overlay.appendChild(drawing)
      const strokes = [["#000", 5], ["", 3]].map(([color, width]) => {     // dark outline below the line
        const el = document.createElementNS(SVG, "polyline")
        el.setAttribute("fill", "none")
        el.setAttribute("stroke", color)
        el.setAttribute("stroke-width", width)
        el.setAttribute("vector-effect", "non-scaling-stroke")
        drawing.appendChild(el)
        return el
      })

      function drawLine() {
        let l = null
        try { l = model.line ? JSON.parse(model.line) : null } catch (e) { l = null }
        const [w, h] = imageSize()
        drawing.setAttribute("viewBox", "0 0 " + w + " " + h)
        for (const el of strokes) el.setAttribute("points", l ? l.points.map((p) => p.join(",")).join(" ") : "")
        if (l) strokes[1].setAttribute("stroke", l.color)
      }

      const mark = document.createElement("div")
      mark.style.cssText = "position:absolute; width:0; height:0; display:none"
      overlay.appendChild(mark)

      function part(css) {
        const el = document.createElement("div")
        el.style.cssText = "position:absolute; box-sizing:border-box; " + css
        mark.appendChild(el)
        return el
      }
      const outline = "box-shadow:0 0 0 1px rgba(0,0,0,0.8); "
      const horizontal = part(outline + "left:-16px; top:-1px; width:32px; height:2px")
      const vertical = part(outline + "left:-1px; top:-16px; width:2px; height:32px")
      const ring = part("left:-7px; top:-7px; width:14px; height:14px; border-radius:50%; border:2px solid; " +
                        "box-shadow:0 0 0 1px rgba(0,0,0,0.8), inset 0 0 0 1px rgba(0,0,0,0.8)")
      const label = part("left:12px; top:8px; font:bold 14px sans-serif; line-height:16px; " +
                         "white-space:nowrap; text-shadow:0 0 3px #000, 0 0 3px #000")

      function imageSize() {
        return [img.naturalWidth || model.image_width, img.naturalHeight || model.image_height]
      }

      function layout() {
        const [w, h] = imageSize()
        wrap.style.aspectRatio = w + " / " + h
      }

      function draw() {
        let c = null
        try { c = model.crosshair ? JSON.parse(model.crosshair) : null } catch (e) { c = null }
        if (!c || !isFinite(c.x) || !isFinite(c.y)) { mark.style.display = "none"; return }
        const [w, h] = imageSize()
        const color = c.color || "#ff2020"
        mark.style.display = "block"
        mark.style.left = (100 * c.x / w) + "%"
        mark.style.top = (100 * c.y / h) + "%"
        horizontal.style.background = color
        vertical.style.background = color
        ring.style.borderColor = color
        label.style.color = color
        label.textContent = c.label || ""
      }

      // Position of a mouse or touch event in pixels of the image
      function toImage(e) {
        const rect = img.getBoundingClientRect()
        const [w, h] = imageSize()
        const x = Math.min(w, Math.max(0, (e.clientX - rect.left) / rect.width * w))
        const y = Math.min(h, Math.max(0, (e.clientY - rect.top) / rect.height * h))
        return [Math.round(10 * x) / 10, Math.round(10 * y) / 10]
      }

      // ---- context menu: right click, or touch and hold
      const menu = document.createElement("div")
      menu.setAttribute("role", "menu")
      menu.style.cssText = "position:absolute; display:none; z-index:10; min-width:130px; max-height:100%; " +
        "overflow:auto; background:#fff; color:#111; border:1px solid #888; border-radius:4px; " +
        "box-shadow:0 2px 8px rgba(0,0,0,0.5); font:14px sans-serif; line-height:20px; cursor:default; padding:2px 0"
      wrap.appendChild(menu)

      // marks the spot the actions are meant for
      const spot = document.createElement("div")
      spot.style.cssText = "position:absolute; display:none; width:12px; height:12px; margin:-6px 0 0 -6px; " +
        "box-sizing:border-box; border:2px solid #fff; border-radius:50%; pointer-events:none; z-index:9; " +
        "box-shadow:0 0 0 1px #000, inset 0 0 0 1px #000"
      wrap.appendChild(spot)

      let menuOpen = false, menuSpot = [0, 0], choices = 0, ignoreClicksUntil = 0, pressed = null, longPressed = false

      function closeMenu() {
        menu.style.display = "none"
        spot.style.display = "none"
        menuOpen = false
      }

      function openMenu(e) {          // e: anything with clientX and clientY
        if (!model.actions || model.actions.length === 0) return false
        const rect = wrap.getBoundingClientRect()
        menuSpot = toImage(e)
        menu.replaceChildren()
        for (const name of model.actions) {
          const item = document.createElement("div")
          item.setAttribute("role", "menuitem")
          item.textContent = name
          item.style.cssText = "padding:6px 14px; white-space:nowrap; cursor:pointer"
          item.addEventListener("pointerenter", () => { item.style.background = "#cde" })
          item.addEventListener("pointerleave", () => { item.style.background = "" })
          item.addEventListener("click", (ev) => {
            ev.stopPropagation()
            closeMenu()
            choices += 1
            model.chosen = JSON.stringify({ action: name, x: menuSpot[0], y: menuSpot[1], n: choices })
          })
          menu.appendChild(item)
        }
        const px = e.clientX - rect.left, py = e.clientY - rect.top
        spot.style.left = px + "px"
        spot.style.top = py + "px"
        spot.style.display = "block"
        menu.style.display = "block"
        // a little beside the pointer or finger, and inside the pane
        const w = menu.offsetWidth, h = menu.offsetHeight
        let left = px + 12, top = py + 12
        if (left + w > rect.width) left = px - 12 - w
        if (top + h > rect.height) top = py - 12 - h
        menu.style.left = Math.max(0, left) + "px"
        menu.style.top = Math.max(0, top) + "px"
        menuOpen = true
        return true
      }

      menu.addEventListener("click", (e) => e.stopPropagation())
      wrap.addEventListener("contextmenu", (e) => {
        if (openMenu(e)) {
          e.preventDefault()          // no menu of the browser
          ignoreClicksUntil = performance.now() + 600
        }
      })

      // Touch and hold: not every browser sends "contextmenu" for it
      wrap.addEventListener("pointerdown", (e) => {
        if (e.pointerType === "mouse" || !e.isPrimary) return
        clearTimeout(pressed && pressed.timer)
        const at = { clientX: e.clientX, clientY: e.clientY }
        pressed = { at: at, timer: setTimeout(() => { if (openMenu(at)) longPressed = true }, 500) }
      })
      wrap.addEventListener("pointermove", (e) => {
        if (pressed && Math.hypot(e.clientX - pressed.at.clientX, e.clientY - pressed.at.clientY) > 10) {
          clearTimeout(pressed.timer)
          pressed = null
        }
      })
      function released() {
        if (pressed) clearTimeout(pressed.timer)
        pressed = null
        if (longPressed) ignoreClicksUntil = performance.now() + 400     // letting go is no click
        longPressed = false
      }
      wrap.addEventListener("pointerup", released)
      wrap.addEventListener("pointercancel", released)

      // Closing without a choice: Escape, or a click elsewhere (which does nothing else)
      function onDocument(e) {
        if (!wrap.isConnected) {      // the pane is gone
          document.removeEventListener("pointerdown", onDocument, true)
          document.removeEventListener("keydown", onDocument, true)
          return
        }
        if (!menuOpen) return
        if (e.type === "keydown") {
          if (e.key === "Escape") closeMenu()
        } else if (!e.composedPath().includes(menu)) {
          closeMenu()
          ignoreClicksUntil = performance.now() + 400
        }
      }
      document.addEventListener("pointerdown", onDocument, true)
      document.addEventListener("keydown", onDocument, true)
      window.addEventListener("resize", closeMenu)
      window.addEventListener("blur", closeMenu)
      model.on("actions", closeMenu)

      let clicks = 0
      wrap.addEventListener("click", (e) => {     // left mouse button or tap, not the right one
        if (performance.now() < ignoreClicksUntil) return
        const [x, y] = toImage(e)
        let old = {}
        try { old = model.crosshair ? JSON.parse(model.crosshair) : {} } catch (err) { old = {} }
        model.crosshair = JSON.stringify({ x: x, y: y, color: old.color || "#ff2020", label: "" })
        clicks += 1
        model.clicked = JSON.stringify({ x: x, y: y, n: clicks })
      })

      img.addEventListener("load", () => { layout(); draw(); drawLine() })
      img.addEventListener("error", () => { img.alt = "video source not reachable: " + model.src })
      let shown = !model.pause_hidden
      const load = () => { if (shown) img.src = model.src; else img.removeAttribute("src") }     // ends the stream
      if (model.pause_hidden) {
        new IntersectionObserver((entries) => {
          const now = entries[entries.length - 1].isIntersecting
          if (now !== shown) { shown = now; load() }
        }).observe(wrap)
      }
      model.on("src", load)
      model.on(["crosshair", "image_width", "image_height"], () => { layout(); draw() })
      model.on(["line", "image_width", "image_height"], drawLine)

      load()
      layout()
      draw()
      drawLine()
      return wrap
    }
    """

    def __init__(self, **params):
        if "sizing_mode" not in params:      # otherwise the width would be the smallest the pane can get
            params.setdefault("width", 640)
        super().__init__(**params)
        self._clicks = 0

    # ------------------------------------------------------------ from Python

    def set_crosshair(self, x, y, color="#ff2020", label=""):
        """Puts the crosshair at the image pixel x, y (0, 0 = top left)."""
        self.crosshair = json.dumps({"x": float(x), "y": float(y), "color": color, "label": label})

    def clear_crosshair(self):
        self.crosshair = ""

    def set_line(self, points, color="#ff2020"):
        """Draws a line through these image pixels [(x, y), ...], beside the crosshair."""
        self.line = json.dumps({"points": [[float(x), float(y)] for x, y in points], "color": color})

    def clear_line(self):
        self.line = ""

    @property
    def crosshair_position(self):
        """(x, y) of the crosshair in image pixels, None if there is none."""
        if not self.crosshair:
            return None
        c = json.loads(self.crosshair)
        return c["x"], c["y"]

    @property
    def chosen_action(self):
        """(name, (x, y)) of the last menu choice, x and y in image pixels where the menu was opened.
        None if nothing was chosen yet."""
        if not self.chosen:
            return None
        c = json.loads(self.chosen)
        return c["action"], (c["x"], c["y"])

    @property
    def clicked_position(self):
        """(x, y) of the last click in image pixels, None if there was none."""
        if not self.clicked:
            return None
        c = json.loads(self.clicked)
        return c["x"], c["y"]


def demo(source, actions=DEMO_ACTIONS):
    """A page with the pane, the position of the last click, and fields to move the crosshair."""
    if source.startswith(("http://", "https://")):
        src = source
    else:
        from jetauto_panel.panels.camera_stream import robot_host
        src = f"http://{robot_host()}:8080/stream?topic={source}"

    camera = CameraCrosshair(src=src, sizing_mode="stretch_width", max_width=1000,   # follows the window
                             actions=list(actions))
    click_text = pn.widgets.StaticText(name="Last click", value="none yet")
    action_text = pn.widgets.StaticText(name="Last menu choice", value="none yet")
    cross_text = pn.widgets.StaticText(name="Crosshair", value="none")
    x_input = pn.widgets.FloatInput(name="x (pixel)", value=320.0, step=10, width=120)
    y_input = pn.widgets.FloatInput(name="y (pixel)", value=200.0, step=10, width=120)
    set_button = pn.widgets.Button(name="Set crosshair", width=130)
    green_button = pn.widgets.Button(name="Set green with label", width=170)
    clear_button = pn.widgets.Button(name="Remove", width=100)

    def clicked(event):
        x, y = camera.clicked_position
        click_text.value = f"x = {x:.1f}, y = {y:.1f}  (click no. {json.loads(event.new)['n']})"
        x_input.value, y_input.value = x, y

    def moved(event):
        position = camera.crosshair_position
        cross_text.value = "none" if position is None else f"x = {position[0]:.1f}, y = {position[1]:.1f}"

    def chosen(event):
        action, (x, y) = camera.chosen_action
        action_text.value = f'"{action}" at x = {x:.1f}, y = {y:.1f}  (choice no. {json.loads(event.new)["n"]})'

    camera.param.watch(clicked, "clicked")
    camera.param.watch(chosen, "chosen")
    camera.param.watch(moved, "crosshair")
    set_button.on_click(lambda event: camera.set_crosshair(x_input.value, y_input.value))
    green_button.on_click(lambda event: camera.set_crosshair(x_input.value, y_input.value, "#00e000", "target"))
    clear_button.on_click(lambda event: camera.clear_crosshair())
    return pn.Column(camera, click_text, cross_text, action_text, pn.Row(x_input, y_input),
                     pn.Row(set_button, green_button, clear_button),
                     sizing_mode="stretch_width", max_width=1000)


if __name__ == "__main__":
    source = sys.argv[1] if len(sys.argv) > 1 else "/depth_cam/rgb0/image_raw"
    # A function, so that every browser tab gets a pane of its own (otherwise all tabs share one crosshair)
    items = sys.argv[2:] or list(DEMO_ACTIONS)
    pn.serve(lambda: demo(source, items), port=22223, allow_websocket_origin=["*"])
