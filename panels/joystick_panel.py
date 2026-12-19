"""Joystick als Panel-Komponente (Panel >= 1.5, JSComponent).

Start:  python joystick.py   oder   panel serve joystick.py

Basiert auf JoyStick (https://github.com/bobboteck/JoyStick)

The MIT License (MIT)
Copyright (c) 2015 Roberto D'Amico (Bobboteck).

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
"""
import json

import panel as pn
import param
from panel.custom import JSComponent

pn.extension()


class Joystick(JSComponent):

    value = param.String(default=json.dumps({"x": 0, "y": 0}))

    size = param.Integer(default=300, bounds=(100, None), constant=True)

    fill_color = param.Color(default="#00AA00")

    stroke_color = param.Color(default="#003300")

    auto_return = param.Boolean(default=True)

    _esm = """
    export function render({ model }) {
      const size = model.size
      const canvas = document.createElement("canvas")
      canvas.width = size
      canvas.height = size
      // verhindert, dass Touch-Gesten die Seite scrollen
      canvas.style.touchAction = "none"
      const ctx = canvas.getContext("2d")

      const center = size / 2
      const radius = (size / 2 - 10) / 2
      const maxMove = radius + 5
      const deadZone = size / 10

      let dx = 0, dy = 0              // Auslenkung in Pixeln
      let pointerId = null            // aktiver Finger bzw. Maus
      let startX = 0, startY = 0

      const clamp = (v) => Math.max(-maxMove, Math.min(maxMove, v))

      function draw() {
        ctx.clearRect(0, 0, size, size)

        ctx.beginPath()
        ctx.arc(center, center, radius + 30, 0, 2 * Math.PI)
        ctx.lineWidth = 2
        ctx.strokeStyle = "#008000"
        ctx.stroke()

        const gradient = ctx.createRadialGradient(center, center, 5, center, center, 200)
        gradient.addColorStop(0, model.fill_color)
        gradient.addColorStop(1, model.stroke_color)
        ctx.beginPath()
        ctx.arc(center + dx, center + dy, radius, 0, 2 * Math.PI)
        ctx.fillStyle = gradient
        ctx.fill()
        ctx.strokeStyle = model.stroke_color
        ctx.stroke()
      }

      function direction() {
        const vertical = dy < -deadZone ? "N" : dy > deadZone ? "S" : ""
        const horizontal = dx < -deadZone ? "W" : dx > deadZone ? "E" : ""
        return vertical + horizontal || "C"
      }

      function send() {
        model.value = JSON.stringify({
          xPosition: center + dx,
          yPosition: center + dy,
          x: Math.round(100 * dx / maxMove),
          y: Math.round(-100 * dy / maxMove),
          cardinalDirection: direction(),
        })
      }

      canvas.addEventListener("pointerdown", (e) => {
        if (pointerId !== null || e.button !== 0) return
        pointerId = e.pointerId
        startX = e.clientX - dx
        startY = e.clientY - dy
        // alle weiteren Events kommen an dieses Canvas, auch ausserhalb
        canvas.setPointerCapture(pointerId)
      })

      canvas.addEventListener("pointermove", (e) => {
        if (e.pointerId !== pointerId) return
        dx = clamp(e.clientX - startX)
        dy = clamp(e.clientY - startY)
        draw()
        send()
      })

      // feuert nach pointerup und pointercancel
      canvas.addEventListener("lostpointercapture", (e) => {
        if (e.pointerId !== pointerId) return
        pointerId = null
        if (model.auto_return) { dx = 0; dy = 0 }
        draw()
        send()
      })

      model.on(["fill_color", "stroke_color"], draw)
      draw()
      return canvas
    }
    """

    def __init__(self, **params):
        size = params.get("size", type(self).size)
        params.setdefault("width", size)
        params.setdefault("height", size)
        super().__init__(**params)


def create_app():
    joy1 = Joystick()
    joy2 = Joystick()

    def callback(event):
        print(event.new)

    joy1.param.watch(callback, "value")
    joy2.param.watch(callback, "value")

    return pn.Row(joy1, joy2)


if __name__ == "__main__":
    pn.serve(create_app, allow_websocket_origin=["*"])
elif __name__.startswith("bokeh"):
    create_app().servable()
